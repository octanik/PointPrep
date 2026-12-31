using System.Globalization;
using System.Text.RegularExpressions;
using PointPrep.Core;
using PointPrep.Core.Geometry;
using PointPrep.Core.IO;

namespace PointPrep.Scanner;

/// <param name="Angle">Rotation of the scanner head in degrees when the photo was taken.</param>
public sealed record Photo(string Path, string Camera, double Angle);

/// <param name="Cloud">Points in the station frame: metres, Z up, origin at the scanner.</param>
/// <param name="Placement">Station frame to the frame of the first station, as aligned by the scanner.</param>
public sealed record Station(int Number, PointCloud Cloud, RigidTransform Placement, IReadOnlyList<Photo> Photos)
{
    /// <summary>Why the raw data could not be used although it was asked for; null when all is well.</summary>
    public string? RawProblem { get; init; }

    public string Name => $"Station {Number}";
}

public enum PointSource
{
    /// <summary>The points as the scanner thinned them: nothing closer than 0.5 m.</summary>
    Filtered,
    /// <summary>Computed from the raw data: more points, less noise, and near surfaces too.</summary>
    Raw,
}

/// <summary>
/// A project folder exactly as the scanner writes it (see docs/scanner-format.md). Only files made by the scanner are read;
/// the folder is never modified.
/// </summary>
public sealed partial class ScanProject
{
    /// <summary>The scanner stores Y down; here Z is up: (x, y, z) → (x, z, −y).</summary>
    private static readonly RigidTransform ToZUp = new(new(1, 0, 0), new(0, 0, 1), new(0, -1, 0), Vec3.Zero);

    public const double DefaultSpacing = 0.005;
    /// <summary>For small things such as thin pipes: about twice the points of the default, the same noise.</summary>
    public const double DenseSpacing = 0.003;

    private ScanProject(string folder, IReadOnlyList<Station> stations, Calibration? calibration, PointSource source, double spacing) =>
        (Folder, Stations, Calibration, Source, Spacing) = (folder, stations, calibration, source, spacing);

    public string Folder { get; }
    public string Name => new DirectoryInfo(Folder).Name;
    public IReadOnlyList<Station> Stations { get; }
    /// <summary>Null when calib.json is missing: the points can still be exported.</summary>
    public Calibration? Calibration { get; }
    /// <summary>What was asked for; <see cref="Station.RawProblem"/> tells about exceptions.</summary>
    public PointSource Source { get; }
    /// <summary>Distance between the points in metres; means nothing to the points of the scanner.</summary>
    public double Spacing { get; }

    /// <summary>How the calibration of the lidar was refined, by the number of the station. Without the stations that do not use
    /// the raw data or have too few surfaces for it.</summary>
    public IReadOnlyDictionary<int, LidarRefinement> Refinements { get; private init; } = new Dictionary<int, LidarRefinement>();

    /// <summary>Whether the folder looks like a scanner project; opening it can still fail.</summary>
    public static bool IsProject(string folder) => Directory.Exists(System.IO.Path.Combine(folder, "filtered"));

    /// <param name="spacing">Distance between the points in metres when they come from the raw data.</param>
    public static ScanProject Open(string folder, PointSource source = PointSource.Filtered, double spacing = DefaultSpacing)
    {
        folder = System.IO.Path.GetFullPath(folder);
        string filtered = System.IO.Path.Combine(folder, "filtered");
        if (!IsProject(folder))
            throw new InvalidDataException($"'{folder}' is not a scan project: the 'filtered' folder is missing.");

        var clouds = new SortedDictionary<int, string>();
        var links = new List<(int From, int To, RigidTransform T)>();
        foreach (string file in Directory.EnumerateFiles(filtered))
        {
            string name = System.IO.Path.GetFileName(file);
            if (CloudName().Match(name) is { Success: true } c) clouds[Number(c.Groups[1])] = file;
            else if (LinkName().Match(name) is { Success: true } l)
                links.Add((Number(l.Groups[1]), Number(l.Groups[2]), ToZUp * ReadTransform(file) * ToZUp.Inverse()));
        }
        if (clouds.Count == 0) throw new InvalidDataException($"No station point clouds (filter1.pcd …) in '{filtered}'.");

        var placed = Place(clouds.Keys.ToArray(), links);
        string calibrationFile = System.IO.Path.Combine(folder, "calibration", "calib.json");
        var calibration = File.Exists(calibrationFile) ? Calibration.Read(calibrationFile) : null;
        var refinements = source == PointSource.Raw && calibration?.Lidar is { } lidar ? Refine(folder, clouds.Keys, lidar) : [];
        // A station that has none of its own gets what the others have in common: the turn differs from one to the next.
        var common = refinements.Count == 0 ? default : new LidarCorrection(refinements.Values.Average(r => r.Correction.Shift), refinements.Values.Average(r => r.Correction.Elevation));
        var stations = new List<Station>();
        foreach (var (number, file) in clouds)
        {
            // One at a time: the raw data of a station takes about a gigabyte while it is read.
            string? problem = null;
            var cloud = source == PointSource.Raw ? ReadRaw(folder, number, calibration, refinements.TryGetValue(number, out var r) ? r.Correction : common, spacing, out problem) : null;
            if (cloud == null)
            {
                cloud = PcdReader.Read(file).Transformed(ToZUp);
                if (cloud.Count == 0) throw new InvalidDataException($"Station {number} has no points.");
            }
            stations.Add(new Station(number, cloud, placed[number], FindPhotos(folder, number)) { RawProblem = problem });
        }
        return new ScanProject(folder, stations, calibration, source, spacing) { Refinements = refinements };
    }

    private static Dictionary<int, LidarRefinement> Refine(string folder, IEnumerable<int> stations, RigidTransform lidar)
    {
        var found = new Dictionary<int, LidarRefinement>();
        foreach (int station in stations)
        {
            // What is wrong with the file is told when the points are read.
            try
            {
                var refiner = new LidarRefiner(lidar);
                refiner.Add(RawStation.Read(BagFile(folder, station)));
                if (refiner.Solve() is { } r) found[station] = r;
            }
            catch (Exception e) when (e is InvalidDataException or IOException or UnauthorizedAccessException) { }
        }
        return found;
    }

    private static string BagFile(string folder, int station) => System.IO.Path.Combine(folder, $"Station{station}", $"task{station}.bag");

    /// <summary>Null and the reason when the raw data cannot be used: the points of the scanner take its place then.</summary>
    private static PointCloud? ReadRaw(string folder, int station, Calibration? calibration, LidarCorrection correction, double spacing, out string? problem)
    {
        string bag = BagFile(folder, station);
        problem = !File.Exists(bag) ? $"{System.IO.Path.GetFileName(bag)} is missing"
                : calibration?.Lidar == null ? "the calibration of the lidar is missing or damaged" : null;
        if (problem != null) return null;
        try
        {
            var cloud = SurfaceThinner.Thin(RawStation.Read(bag).Points(calibration!.Lidar!.Value, correction), spacing);
            if (cloud.Count > 0) return cloud;
            problem = "the raw data has no surfaces";
        }
        catch (Exception e) when (e is InvalidDataException or IOException or UnauthorizedAccessException) { problem = e.Message; }
        return null;
    }

    /// <summary>Chains the pairwise links to the first station.</summary>
    private static Dictionary<int, RigidTransform> Place(int[] numbers, List<(int From, int To, RigidTransform T)> links)
    {
        var placed = new Dictionary<int, RigidTransform> { [numbers[0]] = RigidTransform.Identity };
        for (bool added = true; added;)
        {
            added = false;
            foreach (var (from, to, t) in links)
            {
                if (placed.TryGetValue(to, out var a)) added |= placed.TryAdd(from, a * t);
                else if (placed.TryGetValue(from, out var b)) added |= placed.TryAdd(to, b * t.Inverse());
            }
        }
        var missing = numbers.Where(n => !placed.ContainsKey(n)).ToArray();
        return missing.Length == 0 ? placed : throw new InvalidDataException(
            $"The scanner has not linked station {string.Join(", ", missing)} to station {numbers[0]} (filterN_to_filterM.txt is missing).");
    }

    private static List<Photo> FindPhotos(string folder, int station)
    {
        string root = System.IO.Path.Combine(folder, $"Station{station}");
        if (!Directory.Exists(root)) return [];
        return Directory.EnumerateFiles(root, "camera_*.jpg", SearchOption.AllDirectories)
            .Select(f => (File: f, Match: PhotoName().Match(System.IO.Path.GetFileName(f))))
            .Where(f => f.Match.Success)
            .Select(f => new Photo(f.File, f.Match.Groups[1].Value, Number(f.Match.Groups[2]) / 10.0))
            .OrderBy(p => p.Camera, StringComparer.Ordinal).ThenBy(p => p.Angle).ToList();
    }

    private static RigidTransform ReadTransform(string path)
    {
        try
        {
            return RigidTransform.FromMatrix(File.ReadAllText(path)
                .Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries)
                .Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray());
        }
        catch (Exception e) when (e is FormatException or InvalidDataException)
        {
            throw new InvalidDataException($"{System.IO.Path.GetFileName(path)}: {e.Message}", e);
        }
    }

    private static int Number(Group g) => int.Parse(g.ValueSpan, NumberStyles.None, CultureInfo.InvariantCulture);

    [GeneratedRegex(@"^filter(\d{1,4})\.pcd$", RegexOptions.IgnoreCase)] private static partial Regex CloudName();
    [GeneratedRegex(@"^filter(\d{1,4})_to_filter(\d{1,4})\.txt$", RegexOptions.IgnoreCase)] private static partial Regex LinkName();
    [GeneratedRegex(@"^camera_([a-z]+)_(\d{1,5})_\d+\.jpg$", RegexOptions.IgnoreCase)] private static partial Regex PhotoName();
}

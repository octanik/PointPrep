using PointPrep.Core;
using PointPrep.Core.Geometry;
using PointPrep.Core.IO;
using PointPrep.Core.Registration;

namespace PointPrep.Scanner;

public sealed record ExportOptions
{
    /// <summary>Refine the station placement stored by the scanner.</summary>
    public bool Align { get; init; } = true;
    public bool Color { get; init; } = true;
    public bool Panoramas { get; init; } = true;
    /// <summary>One point cloud instead of one per station; the panoramas keep their own positions.</summary>
    public bool Merge { get; init; }
    public int PanoramaWidth { get; init; } = 8192;
    /// <summary>Only the points inside, in the frame of the exported file. Panoramas are never cropped.</summary>
    public Box3? Crop { get; init; }
    /// <summary>Also save the panoramas as JPEG files here.</summary>
    public string? PanoramaFolder { get; init; }
}

public enum ScanStage { Aligning, Panoramas, Coloring }

public enum ScanWarning { NoCalibration, NoPhotos, NotAligned, NoRawData, NotRefined }

/// <summary>A project that is ready to be shown and exported; the points of its stations are coloured.</summary>
/// <param name="Placements">Final station placements: station frame to the frame of the first station.</param>
/// <param name="Panoramas">JPEG by station; null when there is none.</param>
/// <param name="Warnings">What could not be done and for which station (0 = the whole project).</param>
public sealed record ProcessedScan(ScanProject Project, IReadOnlyList<RigidTransform> Placements, IReadOnlyList<byte[]?> Panoramas,
                                   int PanoramaWidth, IReadOnlyList<(ScanWarning Warning, int Station)> Warnings)
{
    /// <summary>All stations as one cloud.</summary>
    public PointCloud Merged() => PointCloud.Merge(Project.Stations.Select((s, i) => s.Cloud.Transformed(Placements[i])).ToList());

    /// <summary>Everything moved to another frame. The points of the stations are shared, not copied.</summary>
    public ProcessedScan Moved(RigidTransform t) => this with { Placements = Placements.Select(p => t * p).ToArray() };
}

public readonly record struct ExportResult(int Points, int Scans, int Panoramas);

public static class ScanExporter
{
    public static void Export(ScanProject project, string output, ExportOptions options, Action<string> log) =>
        Write(Process(project, options, log), output, options, log);

    /// <summary>The slow part: aligns the stations, colours the points and renders the panoramas. Nothing is written except
    /// the separate panorama files, if asked for.</summary>
    public static ProcessedScan Process(ScanProject project, ExportOptions options, Action<string> log, Action<ScanStage>? stage = null)
    {
        var stations = project.Stations;
        var warnings = new List<(ScanWarning, int)>();
        foreach (var s in stations)
        {
            if (s.RawProblem == null) continue;
            warnings.Add((ScanWarning.NoRawData, s.Number));
            log($"Warning: {s.Name} uses the points of the scanner, because its raw data cannot be used: {s.RawProblem}");
        }
        foreach (var (number, r) in project.Refinements)
        {
            var c = r.Correction;
            log($"Station {number}: lidar calibration refined on {r.Patches} flat pieces: beams moved {c.Shift * 1000:F1} mm and turned {c.Elevation * 180 / Math.PI:F2} degrees, " +
                $"head angle up to {Math.Sqrt(c.TurnCos * c.TurnCos + c.TurnSin * c.TurnSin) * 180 / Math.PI:F2} degrees off; " +
                $"the two sightings of a surface differ by {r.After * 1000:F1} mm instead of {r.Before * 1000:F1} mm");
        }
        if (project.Refinements.Count > 0)
            foreach (var s in stations.Where(s => s.RawProblem == null && !project.Refinements.ContainsKey(s.Number)))
                log($"{s.Name} has too few flat surfaces of its own, so its lidar calibration is the mean of the other stations");
        if (project.Refinements.Count == 0 && project.Source == PointSource.Raw && stations.Any(s => s.RawProblem == null))
        {
            warnings.Add((ScanWarning.NotRefined, 0));
            log("Warning: there are too few flat surfaces to refine the calibration of the lidar, so walls may look double.");
        }
        stage?.Invoke(ScanStage.Aligning);
        var placements = Place(stations, options.Align, log, warnings);

        var panoramas = new byte[]?[stations.Count];
        if (options.Color || options.Panoramas)
        {
            if (project.Calibration is not { } calibration)
            {
                warnings.Add((ScanWarning.NoCalibration, 0));
                log("Warning: calibration/calib.json is missing, so colours and panoramas are left out.");
            }
            else
            {
                stage?.Invoke(ScanStage.Panoramas);
                var photos = new PhotoSet?[stations.Count];
                for (int s = 0; s < stations.Count; s++)
                {
                    if (stations[s].Photos.Count == 0)
                    {
                        warnings.Add((ScanWarning.NoPhotos, stations[s].Number));
                        log($"Warning: {stations[s].Name} has no photos.");
                        continue;
                    }
                    var set = PhotoSet.Load(stations[s], calibration, options.Panoramas && options.PanoramaWidth > 9000);
                    if (options.Color) photos[s] = set;
                    if (!options.Panoramas) continue;
                    var (jpeg, coverage) = PanoramaRenderer.Render(stations[s], set, options.PanoramaWidth);
                    panoramas[s] = jpeg;
                    log($"{stations[s].Name}: panorama {options.PanoramaWidth} x {options.PanoramaWidth / 2}, {coverage:P0} of the sphere photographed");
                    if (options.PanoramaFolder is { } folder)
                        File.WriteAllBytes(Path.Combine(Directory.CreateDirectory(folder).FullName, $"{project.Name}_station{stations[s].Number}.jpg"), jpeg);
                }
                if (options.Color && photos.Any(p => p != null))
                {
                    stage?.Invoke(ScanStage.Coloring);
                    var statistics = Colorizer.Colorize(stations, placements, photos);
                    for (int s = 0; s < stations.Count; s++)
                    {
                        var c = statistics[s];
                        double n = stations[s].Cloud.Count;
                        log($"{stations[s].Name}: colours {c.Photo / n:P1} from its photos, {c.OtherStation / n:P1} from other stations, " +
                            $"{c.Estimated / n:P1} estimated, {c.Grey / n:P1} without a photo (grey)");
                    }
                }
            }
        }

        return new ProcessedScan(project, placements, panoramas, options.PanoramaWidth, warnings);
    }

    /// <summary>Writes the E57 file. Uses only Merge, Panoramas and Crop of the options, so one processed project can be
    /// written several times.</summary>
    public static ExportResult Write(ProcessedScan scan, string output, ExportOptions options, Action<string> log)
    {
        var (stations, placements) = (scan.Project.Stations, scan.Placements);
        var clouds = stations.Select((s, i) => options.Crop is { } box ? s.Cloud.Cropped(box, placements[i]) : s.Cloud).ToList();
        if (clouds.All(c => c.Count == 0)) throw new InvalidDataException("There are no points inside the crop box.");

        // A scan without points would not open everywhere, so a station outside the box is left out with its panorama.
        var used = Enumerable.Range(0, stations.Count).Where(i => options.Merge || clouds[i].Count > 0).ToList();
        foreach (int i in Enumerable.Range(0, stations.Count).Except(used))
            log($"Warning: {stations[i].Name} has no points inside the crop box and is left out.");

        var scans = options.Merge
            ? [new E57Scan(scan.Project.Name, PointCloud.Merge(clouds.Select((c, i) => c.Transformed(placements[i])).ToList()), RigidTransform.Identity)]
            : used.Select(i => new E57Scan(stations[i].Name, clouds[i], placements[i])).ToList();
        var images = used.Select((station, k) => (Station: station, Scan: scans[options.Merge ? 0 : k]))
            .Where(u => options.Panoramas && scan.Panoramas[u.Station] != null)
            .Select(u => new E57Panorama($"{stations[u.Station].Name} panorama", scan.Panoramas[u.Station]!, scan.PanoramaWidth,
                                         scan.PanoramaWidth / 2, placements[u.Station], u.Scan.Id)).ToList();

        // Through a temporary file: a failed export must not destroy an earlier good one.
        string temporary = output + ".part";
        try
        {
            E57Writer.Write(temporary, scans, images);
            File.Move(temporary, output, overwrite: true);
        }
        finally { File.Delete(temporary); }
        var result = new ExportResult(scans.Sum(s => s.Cloud.Count), scans.Count, images.Count);
        log($"Wrote {result.Points:N0} points in {result.Scans} scan(s) and {result.Panoramas} panorama(s): {output}");
        return result;
    }

    /// <summary>Refines every station against all the stations placed before it.</summary>
    private static RigidTransform[] Place(IReadOnlyList<Station> stations, bool align, Action<string> log,
                                          List<(ScanWarning, int)> warnings)
    {
        var placements = stations.Select(s => s.Placement).ToArray();
        for (int s = 1; align && s < stations.Count; s++)
        {
            var target = PointCloud.Merge(Enumerable.Range(0, s).Select(i => stations[i].Cloud.Transformed(placements[i])).ToList());
            // Start from the scanner's link to the previous stations, corrected by what was already refined.
            var start = placements[s - 1] * stations[s - 1].Placement.Inverse() * stations[s].Placement;
            var r = new StationAligner(target).Align(stations[s].Cloud, start);
            placements[s] = r.Transform;
            if (!r.Improved) warnings.Add((ScanWarning.NotAligned, stations[s].Number));
            log(r.Improved
                ? $"{stations[s].Name}: alignment error {r.Before.MedianError * 1000:F1} -> {r.After.MedianError * 1000:F1} mm (overlap {r.After.Overlap:P0})"
                : $"Warning: {stations[s].Name} could not be aligned better than the scanner did (error {r.Before.MedianError * 1000:F1} mm, overlap {r.Before.Overlap:P0}).");
        }
        return placements;
    }
}

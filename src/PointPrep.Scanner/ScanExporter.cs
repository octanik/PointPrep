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
    /// <summary>Also save the panoramas as JPEG files here.</summary>
    public string? PanoramaFolder { get; init; }
}

public static class ScanExporter
{
    public static void Export(ScanProject project, string output, ExportOptions options, Action<string> log)
    {
        var stations = project.Stations;
        var placements = Place(stations, options.Align, log);

        var panoramas = new (byte[] Jpeg, int Width)?[stations.Count];
        if (options.Color || options.Panoramas)
        {
            if (project.Calibration is not { } calibration)
                log("Warning: calibration/calib.json is missing, so colours and panoramas are left out.");
            else
            {
                var photos = new PhotoSet?[stations.Count];
                for (int s = 0; s < stations.Count; s++)
                {
                    if (stations[s].Photos.Count == 0)
                    {
                        log($"Warning: {stations[s].Name} has no photos.");
                        continue;
                    }
                    var set = PhotoSet.Load(stations[s], calibration, options.Panoramas && options.PanoramaWidth > 9000);
                    if (options.Color) photos[s] = set;
                    if (!options.Panoramas) continue;
                    var (jpeg, coverage) = PanoramaRenderer.Render(stations[s], set, options.PanoramaWidth);
                    panoramas[s] = (jpeg, options.PanoramaWidth);
                    log($"{stations[s].Name}: panorama {options.PanoramaWidth} x {options.PanoramaWidth / 2}, {coverage:P0} of the sphere photographed");
                    if (options.PanoramaFolder is { } folder)
                        File.WriteAllBytes(Path.Combine(Directory.CreateDirectory(folder).FullName, $"{project.Name}_station{stations[s].Number}.jpg"), jpeg);
                }
                if (options.Color && photos.Any(p => p != null))
                {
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

        var scans = options.Merge
            ? [new E57Scan(project.Name, PointCloud.Merge(stations.Select((s, i) => s.Cloud.Transformed(placements[i])).ToList()), RigidTransform.Identity)]
            : stations.Select((s, i) => new E57Scan(s.Name, s.Cloud, placements[i])).ToList();
        var images = Enumerable.Range(0, stations.Count).Where(i => panoramas[i] != null)
            .Select(i => new E57Panorama($"{stations[i].Name} panorama", panoramas[i]!.Value.Jpeg, panoramas[i]!.Value.Width,
                                         panoramas[i]!.Value.Width / 2, placements[i], scans[options.Merge ? 0 : i].Id)).ToList();
        E57Writer.Write(output, scans, images);
        log($"Wrote {scans.Sum(s => (long)s.Cloud.Count):N0} points in {scans.Count} scan(s) and {images.Count} panorama(s): {output}");
    }

    /// <summary>Refines every station against all the stations placed before it.</summary>
    private static RigidTransform[] Place(IReadOnlyList<Station> stations, bool align, Action<string> log)
    {
        var placements = stations.Select(s => s.Placement).ToArray();
        for (int s = 1; align && s < stations.Count; s++)
        {
            var target = PointCloud.Merge(Enumerable.Range(0, s).Select(i => stations[i].Cloud.Transformed(placements[i])).ToList());
            // Start from the scanner's link to the previous stations, corrected by what was already refined.
            var start = placements[s - 1] * stations[s - 1].Placement.Inverse() * stations[s].Placement;
            var r = new StationAligner(target).Align(stations[s].Cloud, start);
            placements[s] = r.Transform;
            log(r.Improved
                ? $"{stations[s].Name}: alignment error {r.Before.MedianError * 1000:F1} -> {r.After.MedianError * 1000:F1} mm (overlap {r.After.Overlap:P0})"
                : $"Warning: {stations[s].Name} could not be aligned better than the scanner did (error {r.Before.MedianError * 1000:F1} mm, overlap {r.Before.Overlap:P0}).");
        }
        return placements;
    }
}

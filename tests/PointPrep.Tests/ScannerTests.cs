using System.Globalization;
using System.Text;
using PointPrep.Core.Geometry;
using PointPrep.Scanner;
using SkiaSharp;

namespace PointPrep.Tests;

/// <summary>
/// End-to-end with a synthetic project folder: a sphere of points around the scanner whose colour depends on the direction,
/// photographed by a synthetic fisheye camera at six head angles.
/// </summary>
public class ScannerTests
{
    private const int Width = 800, Height = 600;
    private const double Focal = 400, Radius = 2;
    // Camera 5 cm in front of the axis, tilted a little: X right, Y down, Z forward in the head frame.
    private static readonly RigidTransform Mount = RigidTransform.FromRotationVector(new(0.1, 0, 0), new(0, 0.01, 0.05));

    [Fact]
    public void Export_colours_points_and_places_the_panorama()
    {
        using var folder = new TempFolder();
        WriteProject(folder.Path, stations: 1);
        var project = ScanProject.Open(folder.Path);
        var station = Assert.Single(project.Stations);
        Assert.Equal(6, station.Photos.Count);

        var log = new List<string>();
        ScanExporter.Export(project, folder["out.e57"], new ExportOptions { PanoramaWidth = 1024 }, log.Add);
        Assert.DoesNotContain(log, l => l.StartsWith("Warning"));

        // Point colours: near the horizon every direction is photographed.
        int tested = 0;
        for (int i = 0; i < station.Cloud.Count; i++)
        {
            var d = station.Cloud[i].Normalized();
            if (Math.Abs(d.Z) > 0.35) continue;
            tested++;
            Near(Scene(d), new(station.Cloud.Rgb![3 * i], station.Cloud.Rgb[3 * i + 1], station.Cloud.Rgb[3 * i + 2]), 8);
        }
        Assert.True(tested > 5000);

        // Panorama in the file: centre = +X, a quarter to the right = -Y, as E57 defines.
        var file = new E57TestFile(folder["out.e57"]);
        var spherical = Assert.Single(file.Images).Element("sphericalRepresentation")!;
        using var image = SKBitmap.Decode(file.Blob(spherical.Element("jpegImage")!));
        Assert.Equal((1024, 512), (image.Width, image.Height));
        foreach (var (x, y, d) in new[] { (512, 256, new Vec3(1, 0, 0)), (768, 256, new(0, -1, 0)), (256, 256, new(0, 1, 0)), (512, 199, new(Math.Cos(0.35), 0, Math.Sin(0.35))) })
        {
            var c = image.GetPixel(x, y);
            Near(Scene(d), new(c.Red, c.Green, c.Blue), 10);
        }
    }

    [Fact]
    public void Stations_are_chained_and_a_missing_link_names_the_station()
    {
        using var folder = new TempFolder();
        WriteProject(folder.Path, stations: 3);
        var stations = ScanProject.Open(folder.Path).Stations;
        // Scanner frame (1, 2, 3) per link is (1, 3, -2) with Z up; two links double it.
        Assert.Equal(new Vec3(2, 6, -4), stations[2].Placement.T);

        File.Delete(Path.Combine(folder.Path, "filtered", "filter3_to_filter2.txt"));
        Assert.Contains("station 3", Assert.Throws<InvalidDataException>(() => ScanProject.Open(folder.Path)).Message);
    }

    [Fact]
    public void Merged_export_keeps_every_point_and_panorama_position()
    {
        using var folder = new TempFolder();
        WriteProject(folder.Path, stations: 2);
        var project = ScanProject.Open(folder.Path);
        ScanExporter.Export(project, folder["m.e57"], new ExportOptions { Merge = true, Align = false, PanoramaWidth = 512 }, _ => { });
        var file = new E57TestFile(folder["m.e57"]);
        var scan = Assert.Single(file.Scans);
        Assert.Equal(project.Stations.Sum(s => s.Cloud.Count), (int)scan.Element("points")!.Attribute("recordCount")!);
        Assert.Equal(["0", "3"], file.Images.Select(i => i.Element("pose")!.Element("translation")!.Element("y")!.Value));
        Assert.All(file.Images, i => Assert.Equal(scan.Element("guid")!.Value, i.Element("associatedData3DGuid")!.Value));
    }

    [Fact]
    public void Project_without_calibration_or_photos_is_still_exported()
    {
        using var folder = new TempFolder();
        WriteProject(folder.Path, stations: 1);
        Directory.Delete(Path.Combine(folder.Path, "calibration"), true);
        var log = new List<string>();
        ScanExporter.Export(ScanProject.Open(folder.Path), folder["p.e57"], new ExportOptions(), log.Add);
        Assert.Contains(log, l => l.StartsWith("Warning") && l.Contains("calib.json"));
        var file = new E57TestFile(folder["p.e57"]);
        Assert.Empty(file.Images);
        Assert.Equal(4, file.Points(Assert.Single(file.Scans)).Length);
    }

    private static Vec3 Scene(Vec3 d) => new(128 + 100 * d.X, 128 + 100 * d.Y, 128 + 100 * d.Z);

    private static void Near(Vec3 expected, Vec3 actual, double tolerance) =>
        Assert.True((expected - actual).Length < tolerance, $"expected {expected}, got {actual}");

    // ---------------- Synthetic project ----------------

    /// <summary>The same six photos serve every synthetic station, so they are drawn only once.</summary>
    private static readonly Lazy<byte[][]> Photos =
        new(() => Enumerable.Range(0, 6).AsParallel().AsOrdered().Select(i => TakePhoto(60 * i)).ToArray());

    private static void WriteProject(string folder, int stations)
    {
        string filtered = Directory.CreateDirectory(Path.Combine(folder, "filtered")).FullName;
        for (int s = 1; s <= stations; s++)
        {
            WriteSphere(Path.Combine(filtered, $"filter{s}.pcd"));
            if (s > 1) File.WriteAllText(Path.Combine(filtered, $"filter{s}_to_filter{s - 1}.txt"), "1 0 0 1\n0 1 0 2\n0 0 1 3\n0 0 0 1\n");
            string photos = Directory.CreateDirectory(Path.Combine(folder, $"Station{s}", "camera_middle")).FullName;
            for (int i = 0; i < 6; i++) File.WriteAllBytes(Path.Combine(photos, $"camera_middle_{600 * i}_78.jpg"), Photos.Value[i]);
        }
        string N(double v) => v.ToString("R", CultureInfo.InvariantCulture);
        string Row(Vec3 r, double t) => $"[{N(r.X)},{N(r.Y)},{N(r.Z)},{N(t)}]";
        Directory.CreateDirectory(Path.Combine(folder, "calibration"));
        File.WriteAllText(Path.Combine(folder, "calibration", "calib.json"), $$$"""
            {"camera_info":{"middle":{"K":[{{{Focal}}},0,{{{Width / 2}}},0,{{{Focal}}},{{{Height / 2}}},0,0,1],"coeff":[0,0,0,0]}},
             "out_put":{"middle":{"transform_matrix":[{{{Row(Mount.R0, Mount.T.X)}}},{{{Row(Mount.R1, Mount.T.Y)}}},{{{Row(Mount.R2, Mount.T.Z)}}},[0,0,0,1]]} } }
            """);
    }

    private static void WriteSphere(string path)
    {
        const int n = 20000;
        using var w = new BinaryWriter(File.Create(path));
        w.Write(Encoding.ASCII.GetBytes($"VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {n}\nHEIGHT 1\nPOINTS {n}\nDATA binary\n"));
        for (int i = 0; i < n; i++)
        {
            double z = 1 - (2 * i + 1.0) / n, r = Math.Sqrt(1 - z * z), a = i * 2.399963;
            // Z up (x, y, z) is stored by the scanner as (x, -z, y).
            w.Write((float)(Radius * r * Math.Cos(a))); w.Write((float)(-Radius * z)); w.Write((float)(Radius * r * Math.Sin(a))); w.Write(100f);
        }
    }

    /// <summary>
    /// Written from the definition of the format, not with the code under test: head frame = (y, -z, -x) of the station frame,
    /// the head turned by the angle about its vertical axis, equidistant fisheye.
    /// </summary>
    private static byte[] TakePhoto(double angle)
    {
        double a = angle * Math.PI / 180, cos = Math.Cos(a), sin = Math.Sin(a);
        var pixels = new byte[4 * Width * Height];
        for (int v = 0; v < Height; v++)
            for (int u = 0; u < Width; u++)
            {
                double x = (u + 0.5 - Width / 2) / Focal, y = (v + 0.5 - Height / 2) / Focal, t = Math.Sqrt(x * x + y * y);
                double s = t < 1e-9 ? 1 : Math.Sin(t) / t;
                Vec3 origin = Turn(Mount.T), ray = Turn(Mount.Rotate(new(s * x, s * y, Math.Cos(t))));
                // Where the ray meets the sphere.
                double b = origin.Dot(ray), k = -b + Math.Sqrt(b * b - origin.LengthSquared + Radius * Radius);
                var p = origin + ray * k;
                var c = Scene(new Vec3(-p.Z, p.X, -p.Y) / Radius);
                new[] { (byte)c.X, (byte)c.Y, (byte)c.Z, (byte)255 }.CopyTo(pixels, 4 * (v * Width + u));
            }
        using var image = SKImage.FromPixelCopy(new SKImageInfo(Width, Height, SKColorType.Rgba8888, SKAlphaType.Opaque), pixels);
        using var data = image.Encode(SKEncodedImageFormat.Jpeg, 95);
        return data.ToArray();

        Vec3 Turn(Vec3 p) => new(cos * p.X + sin * p.Z, p.Y, -sin * p.X + cos * p.Z);
    }
}

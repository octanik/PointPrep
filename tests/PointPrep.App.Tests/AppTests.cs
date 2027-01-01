using System.Globalization;
using System.Runtime.CompilerServices;
using System.Text;
using System.Text.Json;
using System.Text.RegularExpressions;
using PointPrep.App.Localization;
using PointPrep.Core.Geometry;
using PointPrep.Core.Measuring;
using PointPrep.Core.Registration;
using PointPrep.Scanner;
using PointPrep.Tests;

namespace PointPrep.App.Tests;

/// <summary>One class: the language is global, and tests of one class do not run in parallel.</summary>
public class AppTests
{
    [Fact]
    public void Shortcuts_are_shown_with_the_keys_of_the_system()
    {
        Assert.Equal("⌘O: avaa", Localizer.ForSystem("Ctrl+O: avaa", mac: true));
        Assert.Equal("Ctrl+O: avaa", Localizer.ForSystem("Ctrl+O: avaa", mac: false));
    }

    /// <summary>The package that is given to others must contain the licenses of what is in it.</summary>
    [Fact]
    public void Licenses_cover_every_package_of_the_program()
    {
        string root = Path.GetFullPath(Path.Combine(Path.GetDirectoryName(ThisFile())!, "..", ".."));
        using var assets = JsonDocument.Parse(File.ReadAllText(Path.Combine(root, "src", "PointPrep.App", "obj", "project.assets.json")));
        var packages = assets.RootElement.GetProperty("libraries").EnumerateObject()
            .Where(l => l.Value.GetProperty("type").GetString() == "package").Select(l => l.Name.Split('/')[0]).ToList();
        var covered = Regex.Matches(File.ReadAllText(Path.Combine(root, "packaging", "licenses", "third-party.txt")), @"^  ([\w.]+) +Copyright", RegexOptions.Multiline)
            .Select(m => m.Groups[1].Value).ToList();
        Assert.Contains("SkiaSharp", packages);
        Assert.All(packages, p => Assert.Contains(covered, c => p == c || p.StartsWith(c + ".")));
    }

    [Fact]
    public void Version_is_a_plain_number() => Assert.Matches(@"^\d+\.\d+\.\d+(-[a-z0-9.]+)?$", PointPrep.Core.Product.Version);

    [Fact]
    public void Both_languages_have_the_same_texts()
    {
        var (fi, en) = (Localizer.Load(Localizer.Finnish), Localizer.Load(Localizer.English));
        Assert.Equal(en.Keys.Order(), fi.Keys.Order());
        foreach (var (key, text) in en) Assert.Equal(Placeholders(text), Placeholders(fi[key]));
        static string[] Placeholders(string s) => Regex.Matches(s, @"\{\d").Select(m => m.Value).Order().ToArray();
    }

    [Fact]
    public void Every_text_used_exists()
    {
        var keys = Localizer.Load(Localizer.English).Keys.ToHashSet();
        string app = Path.Combine(Path.GetDirectoryName(ThisFile())!, "..", "..", "src", "PointPrep.App");
        var used = Regex.Matches(File.ReadAllText(Path.Combine(app, "MainWindow.axaml")), @"\{Binding \[([\w.]+)\]").Select(m => m.Groups[1].Value)
            .Concat(Directory.GetFiles(app, "*.cs").SelectMany(f => Regex.Matches(File.ReadAllText(f),
                @"(?:Loc\[|Instance\[|Format\(|Begin\(|End\(|SetStatus\(|SetError\(|Fail\()""([\w.]+)""").Select(m => m.Groups[1].Value)))
            .Concat(Enum.GetNames<ScanStage>().Select(n => $"Status.{n}")).Concat(Enum.GetNames<ScanWarning>().Select(n => $"Warning.{n}"))
            // Texts chosen with ?: or a switch.
            .Concat(["Status.LevelledOnly", "Status.Straightened", "Status.OriginSet", "Status.OriginAxisSet", "Pick.Floor", "Pick.Wall", "Pick.Origin",
                     "Pick.OriginAxis", "Pick.Across", "Pick.FirstSurface", "Pick.SecondSurface", "Pick.FirstPoint", "Pick.SecondPoint", "Status.Straightening", "Status.Levelled", "Status.Turned"])
            .Concat(Enum.GetNames<MeasureProblem>().Select(n => $"Error.{n}"))
            .Append("Status.Ready").Append("Crop.Start").Append("Crop.Edit").Append("Crop.Accept").ToHashSet();
        Assert.True(used.Count > 40);
        Assert.Empty(used.Except(keys));
        Assert.Empty(keys.Except(used));
    }

    [Fact]
    public async Task Scan_is_opened_cropped_and_exported()
    {
        using var folder = new TempFolder();
        WriteProject(folder.Path);
        var vm = new MainViewModel();
        Assert.False(await vm.OpenAsync(folder["missing"]));
        Assert.True(vm.IsError && vm.IsEmpty);

        Assert.True(await vm.OpenAsync(folder.Path), vm.Status);
        Assert.Equal(1000, vm.Cloud!.Count);
        Assert.True(vm.HasWarnings); // no calibration and no raw data

        // The other source of points gives the same here; without raw data there is nothing to choose from.
        vm.TurnQuarter();
        vm.SourceIndex = 1;
        Assert.True(vm.NeedsReload);
        Assert.True(await vm.ReloadAsync(), vm.Status);
        Assert.Equal((PointSource.Raw, ScanProject.DenseSpacing, false), (vm.Scan!.Project.Source, vm.Scan.Project.Spacing, vm.NeedsReload));
        vm.SourceIndex = 2;
        var reload = vm.ReloadAsync();
        vm.SourceIndex = 0; // too late: the points are already on their way
        Assert.True(await reload, vm.Status);
        Assert.Equal(2, vm.SourceIndex);
        Assert.True(vm.IsFrameChanged && vm.CanUndo && vm.Scan!.Project.Source == PointSource.Filtered);
        Assert.Single(vm.Warnings.Split('\n'));
        vm.Undo();
        Assert.Equal((int)ColorMode.Intensity, vm.ColorModeIndex);
        Assert.Equal(4000, vm.Colors().Length);

        // The first box holds everything, the fields are millimetres.
        vm.ToggleCrop();
        Assert.Equal(1000, vm.Cloud.CountInside(vm.CropBox!.Value));
        Assert.Equal((-10m, 910m), (vm.MinX, vm.MaxX));
        vm.MaxX = 450;
        Assert.Equal(0.45, vm.CropBox!.Value.Max.X);
        vm.MaxX = null;                                    // the field is being typed into
        vm.DragCrop(vm.CropBox.Value with { Min = new(0.05049, -0.01, -0.01) }, finished: true);
        Assert.Equal((50m, 450m), (vm.MinX, vm.MaxX));
        Assert.Equal(0.05, vm.CropBox.Value.Min.X);

        vm.AcceptCrop();
        vm.MaxX = 100;                                     // not editable any more
        Assert.Equal((CropState.Applied, 450m), (vm.Crop, vm.MaxX));
        Assert.True(await vm.ExportAsync(folder["crop.e57"]), vm.Status);
        Assert.Equal(400, Points(folder["crop.e57"]));     // x = 0.1 … 0.4 of ten layers

        // An empty crop is refused, a removed crop exports everything.
        vm.ToggleCrop();
        vm.MaxX = 6000;
        vm.MinX = 5000;
        Assert.False(await vm.ExportAsync(folder["empty.e57"]));
        Assert.True(vm.IsError && !File.Exists(folder["empty.e57"]));
        vm.RemoveCrop();
        Assert.True(await vm.ExportAsync(folder["all.e57"]));
        Assert.Equal(1000, Points(folder["all.e57"]));
        Assert.Equal(["all.e57", "crop.e57"], Directory.GetFiles(folder.Path).Select(Path.GetFileName).Order());

        static int Points(string file) => (int)Assert.Single(new E57TestFile(file).Scans).Element("points")!.Attribute("recordCount")!;
    }

    [Fact]
    public async Task Measurements_follow_the_scan_and_two_clicks_can_be_cancelled()
    {
        // Two walls 2 m apart with the scanner between them.
        var points = Enumerable.Range(0, 20000).Select(i => new Vec3(i % 2 * 2 - 0.7, 0.01 * (i / 2 % 100), 0.01 * (i / 200) - 0.5)).ToArray();
        int Near(Vec3 p) => Enumerable.Range(0, points.Length).MinBy(i => (points[i] - p).LengthSquared);
        using var folder = new TempFolder();
        WriteProject(folder.Path, points);
        var vm = new MainViewModel();
        vm.IsMeasuring = true;
        Assert.False(vm.IsMeasuring); // nothing to measure yet
        Assert.True(await vm.OpenAsync(folder.Path), vm.Status);

        vm.IsMeasuring = true;
        Assert.True(vm.MeasureAcross);
        int wall = Near(new(-0.7, 0.5, 0));
        Assert.Equal(2, vm.Preview(wall)!()!.Value.Distance, 1e-4);
        Assert.False(vm.HasMeasurements);
        vm.Picked(wall);
        Assert.Equal(2, Assert.Single(vm.Measurements).Distance, 1e-4);
        Assert.True(vm.IsMeasuring); // for the next one

        vm.MeasurePoints = true;
        vm.Picked(wall);
        Assert.NotNull(vm.FirstClick);
        Assert.True(vm.CancelFirstClick());
        Assert.False(vm.CancelFirstClick());
        vm.Picked(wall);
        vm.Picked(Near(new(1.3, 0.8, 0.4)));
        Assert.Equal(Math.Sqrt(4 + 0.09 + 0.16), vm.Measurements[1].Distance, 1e-4);

        // Turned with the scan, measured again from the other source, and removed one by one.
        vm.TurnQuarter();
        Assert.True((vm.Measurements[0].Delta - new Vec3(0, 2, 0)).Length < 1e-4);
        vm.SourceIndex = 2;
        Assert.True(await vm.ReloadAsync(), vm.Status);
        Assert.Equal(2, vm.Measurements.Count);
        Assert.True((vm.Measurements[0].Delta - new Vec3(0, 2, 0)).Length < 1e-4);
        Assert.Equal([2, 1], vm.MeasureRows.Select(r => r.Number));
        vm.RemoveMeasurement(1);
        Assert.Equal(MeasureKind.Points, Assert.Single(vm.Measurements).Kind);
        Assert.True(await vm.OpenAsync(folder.Path), vm.Status);
        Assert.False(vm.HasMeasurements);

        // When the points cannot be read again, the list goes back to what is shown.
        Directory.Move(folder["filtered"], folder["gone"]);
        vm.SourceIndex = 1;
        Assert.False(await vm.ReloadAsync());
        Assert.True(vm.SourceIndex == 2 && vm.HasScan && !vm.NeedsReload);
    }

    [Fact]
    public async Task Crooked_room_is_straightened_and_the_origin_goes_to_its_corner()
    {
        // A 3 × 2 × 2 m corner of a room, scanned tilted by 4 and turned by 12 degrees.
        var crooked = RigidTransform.FromRotationVector(new(0.07, 0, 0), new(0.4, -0.3, -1)) * Straightener.Turn(12);
        var random = new Random(4);
        var points = Enumerable.Range(0, 60000).Select(i => (i % 3) switch
        {
            0 => new Vec3(3 * random.NextDouble(), 2 * random.NextDouble(), 0),
            1 => new(3 * random.NextDouble(), 0, 2 * random.NextDouble()),
            _ => new Vec3(0, 2 * random.NextDouble(), 2 * random.NextDouble()),
        }).ToArray();
        int Near(Vec3 p) => Enumerable.Range(0, points.Length).MinBy(i => (points[i] - p).LengthSquared);
        using var folder = new TempFolder();
        WriteProject(folder.Path, points.Select(crooked.Apply).ToArray());
        var vm = new MainViewModel();
        var changes = new List<RigidTransform>();
        vm.CloudMoved += changes.Add;
        Assert.True(await vm.OpenAsync(folder.Path), vm.Status);

        await vm.StraightenAsync();
        Assert.False(vm.IsError, vm.Status);
        Assert.True((vm.Frame.Rotate(crooked.Rotate(Vec3.Unit(2))) - Vec3.Unit(2)).Length < 0.001);
        var straight = vm.Frame;

        // The planes of the floor and the two walls meet in the corner.
        foreach (var (mode, p) in new[] { (PickMode.OriginZ, new Vec3(2, 1, 0)), (PickMode.OriginY, new(2, 0, 1)), (PickMode.OriginX, new(0, 1, 1)) })
        {
            vm.Pick = mode;
            vm.Picked(Near(p));
            Assert.Equal(PickMode.None, vm.Pick);
        }
        for (int i = 0; i < points.Length; i += 1000) Assert.True((vm.Cloud![i] - points[i]).Length < 0.003, $"{vm.Cloud[i]} should be {points[i]}");

        // The crop box follows a quarter turn exactly, and a wrong surface keeps the command on.
        vm.ToggleCrop();
        vm.DragCrop(new(new(1, 0.5, -0.1), new(2, 1.8, 1)), finished: true);
        int inside = vm.Cloud!.CountInside(vm.CropBox!.Value);
        vm.TurnQuarter();
        Assert.True((vm.CropBox!.Value.Min - new Vec3(-1.8, 1, -0.1)).Length < 1e-9 && (vm.CropBox.Value.Max - new Vec3(-0.5, 2, 1)).Length < 1e-9);
        Assert.InRange(vm.Cloud.CountInside(vm.CropBox.Value), inside - 5, inside + 5);
        vm.Pick = PickMode.Wall;
        vm.Picked(Near(new(2, 1, 0)));
        Assert.True(vm.IsError && vm.PickWall);
        vm.Pick = PickMode.None;

        // What is exported is what is shown: the pose of the scan is the frame, the crop is in the same frame.
        inside = vm.Cloud.CountInside(vm.CropBox.Value);
        Assert.True(await vm.ExportAsync(folder["r.e57"]), vm.Status);
        var scan = Assert.Single(new E57TestFile(folder["r.e57"]).Scans);
        Assert.Equal(inside, (int)scan.Element("points")!.Attribute("recordCount")!);
        var t = scan.Element("pose")!.Element("translation")!;
        Assert.Equal(vm.Frame.T.X, double.Parse(t.Element("x")!.Value, CultureInfo.InvariantCulture), 9);

        for (int i = 0; i < 4; i++) vm.Undo();
        Assert.Equal(straight, vm.Frame);
        vm.Undo();
        Assert.False(vm.CanUndo || vm.IsFrameChanged);
        Assert.Equal(10, changes.Count); // five changes and five undos
    }

    [Fact]
    public void Language_changes_texts_and_numbers()
    {
        var vm = new MainViewModel();
        var names = new List<string?>();
        vm.PropertyChanged += (_, e) => names.Add(e.PropertyName);
        try
        {
            Localizer.Instance.Language = Localizer.Finnish;
            Assert.Equal("Valmis", vm.Status);
            Assert.Contains(null, names);
            Assert.Equal("1,5", 1.5.ToString(CultureInfo.CurrentCulture));
        }
        finally { Localizer.Instance.Language = Localizer.English; }
        Assert.Equal("Ready", vm.Status);
    }

    private static string ThisFile([CallerFilePath] string path = "") => path;

    /// <summary>One station, 10 × 10 × 10 points 100 mm apart, stored in the scanner's frame (Y down).</summary>
    private static void WriteProject(string folder) =>
        WriteProject(folder, Enumerable.Range(0, 1000).Select(i => new Vec3(i % 10, i / 10 % 10, i / 100) / 10).ToArray());

    private static void WriteProject(string folder, Vec3[] points)
    {
        using var w = new BinaryWriter(File.Create(Path.Combine(Directory.CreateDirectory(Path.Combine(folder, "filtered")).FullName, "filter1.pcd")));
        w.Write(Encoding.ASCII.GetBytes($"VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {points.Length}\nHEIGHT 1\nPOINTS {points.Length}\nDATA binary\n"));
        foreach (var p in points)
        {
            w.Write((float)p.X); w.Write((float)-p.Z); w.Write((float)p.Y); w.Write(100f);
        }
    }
}

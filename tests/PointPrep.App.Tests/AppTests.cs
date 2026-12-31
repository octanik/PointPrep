using System.Globalization;
using System.Runtime.CompilerServices;
using System.Text;
using System.Text.RegularExpressions;
using PointPrep.App.Localization;
using PointPrep.Core.Geometry;
using PointPrep.Scanner;
using PointPrep.Tests;

namespace PointPrep.App.Tests;

/// <summary>One class: the language is global, and tests of one class do not run in parallel.</summary>
public class AppTests
{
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
        Assert.True(vm.HasWarnings); // no calibration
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
    private static void WriteProject(string folder)
    {
        using var w = new BinaryWriter(File.Create(Path.Combine(Directory.CreateDirectory(Path.Combine(folder, "filtered")).FullName, "filter1.pcd")));
        w.Write(Encoding.ASCII.GetBytes("VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 1000\nHEIGHT 1\nPOINTS 1000\nDATA binary\n"));
        for (int i = 0; i < 1000; i++)
        {
            var p = new Vec3(i % 10, i / 10 % 10, i / 100) / 10;
            w.Write((float)p.X); w.Write((float)-p.Z); w.Write((float)p.Y); w.Write(100f);
        }
    }
}

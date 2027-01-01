using System.Diagnostics;
using System.Globalization;
using System.Text;
using PointPrep.Core;
using PointPrep.Core.Geometry;
using PointPrep.Core.Registration;
using PointPrep.Scanner;

const string Usage = """
    PointPrep - from a project folder of the Owl scanner to a coloured E57 file

    pointprep info <project folder>
    pointprep export <project folder> -o <file.e57> [options]
    pointprep --version

    Options
      --scanner-points         the points as the scanner thinned them, not computed from the raw data
      --spacing <mm>           distance between the points computed from the raw data (2-50, default 5)
      --merge                  one point cloud instead of one scan per station
      --straighten             level the floors and turn the walls parallel to the axes
      --crop <box>             only the points inside x0,y0,z0,x1,y1,z1 (metres, after --straighten)
      --no-align               keep the station placement stored by the scanner
      --no-color               no point colours
      --no-panorama            no panoramas
      --panorama-width <px>    width of the panoramas (default 8192, height is half of it)
      --save-panoramas <dir>   also save the panoramas as JPEG files
      --force                  overwrite an existing file
    """;

Console.OutputEncoding = Encoding.UTF8;
try
{
    return args switch
    {
        ["info", var folder] => Info(folder),
        ["export", var folder, .. var rest] => Export(folder, rest),
        [] or ["-h" or "--help"] => Print(Usage, 0),
        ["--version"] => Print($"pointprep {Product.Version}", 0),
        _ => throw new ArgumentException("Unknown command."),
    };
}
catch (ArgumentException e) { Console.Error.WriteLine($"{e.Message}\n\n{Usage}"); return 2; }
catch (Exception e) when (e is IOException or InvalidDataException or UnauthorizedAccessException)
{
    Console.Error.WriteLine($"Error: {e.Message}");
    return 1;
}

static int Print(string text, int code) { Console.WriteLine(text); return code; }

static int Info(string folder)
{
    var project = ScanProject.Open(folder);
    Console.WriteLine($"{project.Name}: {project.Stations.Count} station(s), calibration {(project.Calibration != null ? "found" : "MISSING")}");
    foreach (var s in project.Stations)
        Console.WriteLine($"  {s.Name}: {s.Cloud.Count:N0} points, {s.Photos.Count} photos, " +
                          $"position {s.Placement.T.X:F3} {s.Placement.T.Y:F3} {s.Placement.T.Z:F3} m");
    return 0;
}

static int Export(string folder, string[] args)
{
    string? output = null;
    var source = PointSource.Raw;
    double spacing = ScanProject.DefaultSpacing;
    bool force = false, straighten = false;
    var options = new ExportOptions();
    for (int i = 0; i < args.Length; i++)
    {
        string Value() => ++i < args.Length ? args[i] : throw new ArgumentException($"{args[i - 1]} needs a value.");
        switch (args[i])
        {
            case "-o" or "--output": output = Path.GetFullPath(Value()); break;
            case "--scanner-points": source = PointSource.Filtered; break;
            case "--spacing":
                if (!double.TryParse(Value(), NumberStyles.Float, CultureInfo.InvariantCulture, out double mm) || mm is not (>= 2 and <= 50))
                    throw new ArgumentException("The spacing must be from 2 to 50 millimetres.");
                spacing = mm / 1000;
                break;
            case "--merge": options = options with { Merge = true }; break;
            case "--no-align": options = options with { Align = false }; break;
            case "--no-color": options = options with { Color = false }; break;
            case "--no-panorama": options = options with { Panoramas = false }; break;
            case "--save-panoramas": options = options with { PanoramaFolder = Path.GetFullPath(Value()) }; break;
            case "--panorama-width":
                if (!int.TryParse(Value(), NumberStyles.None, CultureInfo.InvariantCulture, out int width) || width is < 512 or > 16384 || width % 2 != 0)
                    throw new ArgumentException("The panorama width must be an even number from 512 to 16384.");
                options = options with { PanoramaWidth = width };
                break;
            case "--crop":
                var v = Value().Split(',').Select(t => double.TryParse(t, NumberStyles.Float, CultureInfo.InvariantCulture, out double d) ? d : double.NaN).ToArray();
                if (v.Length != 6 || v.Any(d => !double.IsFinite(d)))
                    throw new ArgumentException("Give the crop box as six numbers: x0,y0,z0,x1,y1,z1.");
                options = options with { Crop = Box3.FromCorners(new(v[0], v[1], v[2]), new(v[3], v[4], v[5])) };
                break;
            case "--straighten": straighten = true; break;
            case "--force": force = true; break;
            default: throw new ArgumentException($"Unknown option '{args[i]}'.");
        }
    }
    if (output == null) throw new ArgumentException("Give the output file with -o.");
    if (File.Exists(output) && !force) throw new IOException($"'{output}' already exists (use --force to overwrite).");
    Directory.CreateDirectory(Path.GetDirectoryName(output)!);

    var clock = Stopwatch.StartNew();
    var scan = ScanExporter.Process(ScanProject.Open(folder, source, spacing), options, Console.WriteLine);
    if (straighten)
    {
        if (Straightener.Find(scan.Merged()) is { } s)
        {
            scan = scan.Moved(s.Rotation);
            Console.WriteLine($"Straightened: tilt {s.TiltDegrees:F2} degrees, " + (s.Walls ? $"turn {s.TurnDegrees:F2} degrees" : "no main wall direction found"));
        }
        else Console.WriteLine("Warning: no horizontal surfaces found, so the scan was not straightened.");
    }
    ScanExporter.Write(scan, output, options, Console.WriteLine);
    Console.WriteLine($"Done in {clock.Elapsed.TotalSeconds:F1} s");
    return 0;
}

using System.ComponentModel;
using System.Runtime.CompilerServices;
using PointPrep.App.Localization;
using PointPrep.Core;
using PointPrep.Core.Geometry;
using PointPrep.Scanner;

namespace PointPrep.App;

public enum CropState { Off, Editing, Applied }
public enum ColorMode { Photo, Intensity, Station }

public sealed record StationRow(string Name, string Points);

/// <summary>State of the window. Slow work runs in the background; every property changes on the thread that called.</summary>
public sealed partial class MainViewModel : INotifyPropertyChanged
{
    private static readonly (byte R, byte G, byte B)[] StationColors =
        [(255, 170, 70), (90, 180, 255), (130, 220, 120), (240, 120, 180), (220, 220, 110), (170, 140, 255)];

    private static Localizer Loc => Localizer.Instance;

    public MainViewModel() => Loc.PropertyChanged += (_, e) =>
    {
        if (e.PropertyName == "Item") Changed(null); // texts put together here follow the language too
    };

    public event PropertyChangedEventHandler? PropertyChanged;
    private void Changed([CallerMemberName] string? name = null) => PropertyChanged?.Invoke(this, new(name));

    // ---------------- Scan ----------------

    public ProcessedScan? Scan { get; private set; }
    /// <summary>All stations in the user's frame, as shown.</summary>
    public PointCloud? Cloud { get; private set; }
    public bool HasScan => Scan != null;
    public bool IsEmpty => !HasScan && !IsBusy;
    public bool CanExport => HasScan && !IsBusy;

    public string Title => Scan == null ? "PointPrep" : $"{Scan.Project.Name} – PointPrep";

    public IReadOnlyList<StationRow> Stations => Scan?.Project.Stations
        .Select(s => new StationRow(Loc.Format("Station", s.Number), Loc.Format("Points", s.Cloud.Count))).ToList() ?? [];

    /// <summary>Things the user should know about the open project, one per line.</summary>
    public string Warnings => Scan == null ? "" : string.Join("\n", Scan.Warnings.Select(w => Loc.Format($"Warning.{w.Warning}", w.Station)));
    public bool HasWarnings => Warnings.Length > 0;

    /// <summary>False when the folder could not be opened; the previous scan stays then.</summary>
    public Task<bool> OpenAsync(string folder) => LoadAsync(folder, keep: false);

    /// <summary>In the order of the list in the window.</summary>
    private static readonly (PointSource Source, double Spacing)[] Sources =
        [(PointSource.Raw, ScanProject.DefaultSpacing), (PointSource.Raw, ScanProject.DenseSpacing), (PointSource.Filtered, ScanProject.DefaultSpacing)];

    private int _source, _openSource;
    /// <summary>0 = computed from the raw data, 1 = the same with denser points, 2 = the points of the scanner.
    /// An open project must be reloaded after a change.</summary>
    public int SourceIndex
    {
        get => _source;
        set
        {
            if (value < 0 || value == _source || IsBusy) return; // a combo box reports -1 while its items change
            _source = value;
            Changed();
        }
    }

    /// <summary>The open project has other points than the chosen ones.</summary>
    public bool NeedsReload => HasScan && _source != _openSource;

    /// <summary>Reads the open project again with the chosen points. Orientation, origin and crop stay.</summary>
    public async Task<bool> ReloadAsync()
    {
        if (!CanExport) return false;
        if (await LoadAsync(Scan!.Project.Folder, keep: true)) return true;
        _source = _openSource;
        Changed(nameof(SourceIndex));
        return false;
    }

    private async Task<bool> LoadAsync(string folder, bool keep)
    {
        if (IsBusy) return false;
        if (!ScanProject.IsProject(folder))
        {
            SetError("Error.NotProject");
            return false;
        }
        Begin("Status.Reading");
        var frame = Frame;
        int chosen = _source;
        var (source, spacing) = Sources[chosen];
        var stages = new Progress<ScanStage>(s => { if (IsBusy) SetStatus($"Status.{s}"); });
        try
        {
            var (scan, cloud) = await Task.Run(() =>
            {
                var s = ScanExporter.Process(ScanProject.Open(folder, source, spacing), new ExportOptions(), _ => { }, ((IProgress<ScanStage>)stages).Report);
                return (s, (keep ? s.Moved(frame) : s).Merged());
            });
            (Scan, Cloud, _openSource) = (scan, cloud, chosen);
            if (!keep)
            {
                (Crop, _cropBox) = (CropState.Off, default);
                ForgetFrame();
                _colorMode = cloud.Rgb != null ? ColorMode.Photo : ColorMode.Intensity;
            }
            else MeasureAgain();
            End("Status.Opened", scan.Project.Name, cloud.Count, scan.Project.Stations.Count);
            return true;
        }
        catch (Exception e)
        {
            Fail("Error.Open", e);
            return false;
        }
    }

    // ---------------- Colours ----------------

    private ColorMode _colorMode;
    public int ColorModeIndex
    {
        get => (int)_colorMode;
        set
        {
            if (value < 0 || value == (int)_colorMode) return; // a combo box reports -1 while its items change
            _colorMode = (ColorMode)value;
            Changed();
        }
    }

    /// <summary>RGBA for the view.</summary>
    public byte[] Colors()
    {
        if (Cloud is not { } cloud) return [];
        var rgba = new byte[4 * cloud.Count];
        var ends = new List<int>();
        foreach (var s in Scan!.Project.Stations) ends.Add((ends.Count > 0 ? ends[^1] : 0) + s.Cloud.Count);
        Parallel.For(0, cloud.Count, i =>
        {
            byte grey = (byte)(255 * Math.Sqrt(Math.Clamp(cloud.Intensity[i], 0, 1))); // dark surfaces would vanish otherwise
            var (r, g, b) = (grey, grey, grey);
            if (_colorMode == ColorMode.Photo && cloud.Rgb is { } rgb) (r, g, b) = (rgb[3 * i], rgb[3 * i + 1], rgb[3 * i + 2]);
            else if (_colorMode == ColorMode.Station)
            {
                var c = StationColors[ends.FindIndex(e => i < e) % StationColors.Length];
                double k = 0.35 + 0.65 * grey / 255;
                (r, g, b) = ((byte)(k * c.R), (byte)(k * c.G), (byte)(k * c.B));
            }
            (rgba[4 * i], rgba[4 * i + 1], rgba[4 * i + 2], rgba[4 * i + 3]) = (r, g, b, 255);
        });
        return rgba;
    }

    // ---------------- Crop ----------------

    private Box3 _cropBox;

    public CropState Crop { get; private set; }
    /// <summary>Null when nothing is cropped.</summary>
    public Box3? CropBox => Crop == CropState.Off ? null : _cropBox;
    public bool IsCropEditing => Crop == CropState.Editing;
    public bool IsCropped => Crop != CropState.Off;
    public string CropButton => Loc[Crop switch { CropState.Off => "Crop.Start", CropState.Editing => "Crop.Accept", _ => "Crop.Edit" }];
    public string CropSize => IsCropped ? Loc.Format("Crop.Size", 1000 * _cropBox.Size.X, 1000 * _cropBox.Size.Y, 1000 * _cropBox.Size.Z) : "";
    public string CropPoints => IsCropped && Cloud != null ? Loc.Format("Crop.Points", Cloud.CountInside(_cropBox), Cloud.Count) : "";

    /// <summary>Off → editing → applied → editing …</summary>
    public void ToggleCrop()
    {
        if (Cloud == null || IsBusy) return;
        if (Crop == CropState.Off) _cropBox = Rounded(Cloud.Bounds().Expanded(0.01));
        Pick = PickMode.None;
        SetCrop(Crop == CropState.Editing ? CropState.Applied : CropState.Editing);
    }

    public void AcceptCrop() { if (IsCropEditing) SetCrop(CropState.Applied); }
    public void RemoveCrop() => SetCrop(CropState.Off);

    private void SetCrop(CropState state)
    {
        Crop = state;
        CropChanged();
        foreach (string name in (string[])[nameof(Crop), nameof(IsCropEditing), nameof(IsCropped), nameof(CropButton)]) Changed(name);
    }

    /// <summary>From the grips. A finished box is in whole millimetres, as the fields show it.</summary>
    public void DragCrop(Box3 box, bool finished)
    {
        if (!IsCropEditing) return;
        _cropBox = finished ? Rounded(box) : box;
        CropChanged();
    }

    public decimal? MinX { get => Side(0, false); set => SetSide(0, false, value); }
    public decimal? MaxX { get => Side(0, true); set => SetSide(0, true, value); }
    public decimal? MinY { get => Side(1, false); set => SetSide(1, false, value); }
    public decimal? MaxY { get => Side(1, true); set => SetSide(1, true, value); }
    public decimal? MinZ { get => Side(2, false); set => SetSide(2, false, value); }
    public decimal? MaxZ { get => Side(2, true); set => SetSide(2, true, value); }

    private decimal Side(int axis, bool max) => (decimal)Math.Round(1000 * (max ? _cropBox.Max : _cropBox.Min)[axis]);

    private void SetSide(int axis, bool max, decimal? mm)
    {
        // Null while the field is being typed into; an equal value is only the echo of a change made here.
        if (mm is not { } v || v == Side(axis, max) || !IsCropEditing) return;
        double value = (double)Math.Clamp(v, -1_000_000, 1_000_000) / 1000;
        _cropBox = _cropBox.WithAxisRange(axis, value, (max ? _cropBox.Min : _cropBox.Max)[axis]);
        CropChanged();
    }

    private void CropChanged()
    {
        foreach (string name in (string[])[nameof(CropBox), nameof(CropSize), nameof(CropPoints), nameof(MinX), nameof(MaxX),
                                           nameof(MinY), nameof(MaxY), nameof(MinZ), nameof(MaxZ)]) Changed(name);
    }

    private static Box3 Rounded(Box3 b)
    {
        static Vec3 Mm(Vec3 v) => new(Math.Round(v.X, 3), Math.Round(v.Y, 3), Math.Round(v.Z, 3));
        return new(Mm(b.Min), Mm(b.Max));
    }

    // ---------------- Export ----------------

    /// <summary>0 = separate stations, 1 = one point cloud.</summary>
    public int ExportLayout { get; set { if (value >= 0) field = value; } }
    public bool ExportPanoramas { get; set; } = true;

    public string SuggestedFileName => Scan == null ? "" : Scan.Project.Name + (IsCropped ? "_crop" : "") + ".e57";

    public async Task<bool> ExportAsync(string path)
    {
        if (!CanExport) return false;
        if (CropBox is { } box && Cloud!.CountInside(box) == 0)
        {
            SetError("Error.EmptyCrop");
            return false;
        }
        var (scan, options) = (Scan!.Moved(Frame), new ExportOptions { Merge = ExportLayout == 1, Panoramas = ExportPanoramas, Crop = CropBox });
        Begin("Status.Exporting");
        try
        {
            var result = await Task.Run(() => ScanExporter.Write(scan, path, options, _ => { }));
            End("Status.Exported", result.Points, result.Panoramas, path);
            return true;
        }
        catch (Exception e)
        {
            Fail("Error.Export", e);
            return false;
        }
    }

    // ---------------- Status ----------------

    private (string Key, object?[] Arguments) _status = ("Status.Ready", []);

    public string Status => Loc.Format(_status.Key, _status.Arguments);
    public bool IsError { get; private set; }
    public bool IsBusy { get; private set; }
    public bool IsIdle => !IsBusy;

    private void SetStatus(string key, params object?[] arguments) => Set(key, arguments, false);
    private void SetError(string key, params object?[] arguments) => Set(key, arguments, true);

    private void Set(string key, object?[] arguments, bool error)
    {
        (_status, IsError) = ((key, arguments), error);
        Changed(nameof(Status));
        Changed(nameof(IsError));
    }

    private void Begin(string key)
    {
        Pick = PickMode.None;
        IsBusy = true;
        SetStatus(key);
        Changed(null);
    }

    private void End(string key, params object?[] arguments)
    {
        IsBusy = false;
        SetStatus(key, arguments);
        Changed(null);
    }

    private void Fail(string key, Exception e)
    {
        IsBusy = false;
        SetError(key, e.Message);
        Changed(null);
    }
}

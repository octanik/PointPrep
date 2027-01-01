using PointPrep.Core.Geometry;
using PointPrep.Core.Measuring;
using PointPrep.Viewer;

namespace PointPrep.App;

/// <summary>One finished measurement as the list shows it.</summary>
public sealed record MeasureRow(int Number, string Text, string Details);

/// <summary>Measuring: only looks at the cloud, nothing of it is exported.</summary>
public sealed partial class MainViewModel
{
    /// <param name="A">Clicked places, so that the same can be measured again from other points.</param>
    /// <param name="Viewer">The scanner that saw the first one.</param>
    private sealed record Measured(int Number, Measurement Result, Vec3 A, Vec3 B, Vec3 Viewer);

    private readonly List<Measured> _measured = [];
    private Vec3? _firstClick;
    private PickMode _lastMeasure = PickMode.MeasureAcross;

    public bool IsMeasuring { get => IsMeasure(_pick); set => Toggle(value ? _lastMeasure : _pick, value); }
    public bool MeasureAcross { get => _pick == PickMode.MeasureAcross; set => Toggle(PickMode.MeasureAcross, value); }
    public bool MeasureSurfaces { get => _pick == PickMode.MeasureSurfaces; set => Toggle(PickMode.MeasureSurfaces, value); }
    public bool MeasurePoints { get => _pick == PickMode.MeasurePoints; set => Toggle(PickMode.MeasurePoints, value); }

    public IReadOnlyList<Measurement> Measurements => _measured.Select(m => m.Result).ToList();
    public bool HasMeasurements => _measured.Count > 0;
    /// <summary>The newest first.</summary>
    public IReadOnlyList<MeasureRow> MeasureRows => _measured.AsEnumerable().Reverse()
        .Select(m => new MeasureRow(m.Number, MeasureText(m.Result), Details(m.Result))).ToList();
    /// <summary>The first of two places has been clicked.</summary>
    public Vec3? FirstClick => _firstClick;

    public static string MeasureText(Measurement m) => Loc.Format("Measure.Value", 1000 * m.Distance);

    private static string Details(Measurement m) => m.Kind == MeasureKind.Points
        ? Loc.Format("Measure.Delta", 1000 * m.Delta.X, 1000 * m.Delta.Y, 1000 * m.Delta.Z)
        : m.IsBetweenSurfaces ? Loc.Format("Measure.Between", m.Angle) : Loc["Measure.Obstacle"];

    private static bool IsMeasure(PickMode mode) => mode is PickMode.MeasureAcross or PickMode.MeasureSurfaces or PickMode.MeasurePoints;

    /// <summary>What a click here would give; null when nothing. Reads only values taken at once, so it may run in the background.</summary>
    public Func<Measurement?>? Preview(int index)
    {
        if (!CanExport || !IsMeasure(_pick) || Cloud is not { } cloud || index < 0 || index >= cloud.Count) return null;
        var (mode, first, at, crop) = (_pick, _firstClick, cloud[index], CropBox);
        if (mode == PickMode.MeasureAcross)
        {
            var viewer = ScannerOf(index);
            return () => Measurer.Across(cloud, at, viewer, crop).Result;
        }
        if (first is not { } a) return null;
        return mode == PickMode.MeasurePoints ? () => Measurer.Points(a, at) : () => Measurer.Surfaces(cloud, a, at).Result;
    }

    private void Measure(int index)
    {
        var (at, viewer) = (Cloud![index], ScannerOf(index));
        if (_pick == PickMode.MeasureAcross)
        {
            Add(Measurer.Across(Cloud, at, viewer, CropBox), at, at, viewer);
            return;
        }
        if (_firstClick is not { } a)
        {
            // Told at once, not after the second click.
            if (_pick == PickMode.MeasureSurfaces && Measurer.SurfaceAt(Cloud, at) == null) { SetError("Error.NotFlat"); return; }
            SetFirstClick(at);
            SetStatus(_pick == PickMode.MeasureSurfaces ? "Pick.SecondSurface" : "Pick.SecondPoint");
            return;
        }
        Add(_pick == PickMode.MeasurePoints ? (Measurer.Points(a, at), default) : Measurer.Surfaces(Cloud, a, at), a, at, viewer);
    }

    private void Add((Measurement? Result, MeasureProblem Problem) measured, Vec3 a, Vec3 b, Vec3 viewer)
    {
        if (measured.Result is not { } m) { SetError($"Error.{measured.Problem}"); return; }
        _measured.Add(new(_measured.Count > 0 ? _measured[^1].Number + 1 : 1, m, a, b, viewer));
        SetFirstClick(null);
        MeasurementsChanged();
        SetStatus("Status.Measured", 1000 * m.Distance);
    }

    /// <summary>Forgets the first click. False when there is none.</summary>
    public bool CancelFirstClick()
    {
        if (_firstClick == null) return false;
        SetFirstClick(null);
        ShowPickHelp();
        return true;
    }

    public void RemoveMeasurement(int number)
    {
        _measured.RemoveAll(m => m.Number == number);
        MeasurementsChanged();
    }

    public void RemoveLastMeasurement() { if (HasMeasurements) RemoveMeasurement(_measured[^1].Number); }

    public void ClearMeasurements()
    {
        _measured.Clear();
        MeasurementsChanged();
    }

    private void SetFirstClick(Vec3? at)
    {
        _firstClick = at;
        Changed(nameof(FirstClick));
    }

    private void MeasurementsChanged()
    {
        foreach (string name in (string[])[nameof(Measurements), nameof(HasMeasurements), nameof(MeasureRows)]) Changed(name);
    }

    /// <summary>The measurements stay on the surfaces when the scan is turned or moved.</summary>
    private void MoveMeasurements(RigidTransform t)
    {
        for (int i = 0; i < _measured.Count; i++)
            _measured[i] = _measured[i] with
            {
                Result = _measured[i].Result.Moved(t), A = t.Apply(_measured[i].A), B = t.Apply(_measured[i].B), Viewer = t.Apply(_measured[i].Viewer),
            };
        if (_firstClick is { } a) SetFirstClick(t.Apply(a));
        MeasurementsChanged();
    }

    /// <summary>The same places from other points; what cannot be measured from them is left out.</summary>
    private void MeasureAgain()
    {
        var cloud = Cloud!;
        for (int i = _measured.Count - 1; i >= 0; i--)
        {
            var m = _measured[i];
            Measurement? again = m.Result.Kind switch
            {
                MeasureKind.Across => Measurer.Across(cloud, m.A, m.Viewer, CropBox).Result,
                MeasureKind.Surfaces => Measurer.Surfaces(cloud, m.A, m.B).Result,
                _ => m.Result,
            };
            if (again is { } r) _measured[i] = m with { Result = r };
            else _measured.RemoveAt(i);
        }
    }

    private Vec3 ScannerOf(int index)
    {
        var stations = Scan!.Project.Stations;
        int s = 0;
        for (int end = stations[0].Cloud.Count; index >= end && s < stations.Count - 1; end += stations[s].Cloud.Count) s++;
        return Frame.Apply(Scan.Placements[s].T);
    }

    // ---------------- Inside ----------------

    /// <summary>The scanners in the user's frame: places inside the building to look around from.</summary>
    public IReadOnlyList<Standpoint> Scanners => Scan?.Project.Stations.Select((s, i) => new Standpoint(s.Number, Frame.Apply(Scan.Placements[i].T))).ToList() ?? [];

    /// <summary>The photos around the scanners in the user's frame.</summary>
    public IReadOnlyList<Panorama> Panoramas => Scan == null ? []
        : Scan.Placements.Zip(Scan.Panoramas).Where(p => p.Second != null).Select(p => new Panorama(Frame * p.First, p.Second!, Scan.PanoramaWidth)).ToList();

    /// <summary>Tells how to move inside the cloud; on leaving the text goes away unless something else was said since. A command that is on keeps its own.</summary>
    public void ShowInsideHelp(bool inside)
    {
        if (inside && _pick == PickMode.None) SetStatus("Status.Inside");
        else if (!inside && _status.Key == "Status.Inside") SetStatus("Status.Ready");
    }
}

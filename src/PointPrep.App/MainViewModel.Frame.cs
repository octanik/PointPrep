using PointPrep.Core.Geometry;
using PointPrep.Core.Registration;

namespace PointPrep.App;

/// <summary>What the next click in the view means.</summary>
public enum PickMode { None, Floor, Wall, Origin, OriginX, OriginY, OriginZ, MeasureAcross, MeasureSurfaces, MeasurePoints }

/// <summary>
/// Orientation and origin. The scan itself never changes: there is one transform from the frame of station 1 to the user's
/// frame, and the shown cloud and the exported file both come from it. Rotations keep the origin where it is.
/// </summary>
public sealed partial class MainViewModel
{
    private static readonly double LevelCos = Math.Cos(Math.PI / 4), FacingCos = Math.Cos(10 * Math.PI / 180);

    private readonly Stack<RigidTransform> _undo = [];

    /// <summary>The frame of station 1 to the frame that is shown and exported.</summary>
    public RigidTransform Frame { get; private set; } = RigidTransform.Identity;

    /// <summary>The cloud moved by the given change; the crop box has followed it.</summary>
    public event Action<RigidTransform>? CloudMoved;

    public bool CanUndo => _undo.Count > 0;
    public bool IsFrameChanged => Frame != RigidTransform.Identity;

    public string FrameText
    {
        get
        {
            // The scan's own vertical seen in the new frame gives the tilt; what is left is the turn.
            var up = Frame.Rotate(Vec3.Unit(2));
            var turn = Straightener.Level(up) * (Frame with { T = Vec3.Zero });
            double tilt = Math.Atan2(Math.Sqrt(up.X * up.X + up.Y * up.Y), up.Z) * 180 / Math.PI;
            return Loc.Format("Frame.Text", tilt, Math.Atan2(turn.R1.X, turn.R0.X) * 180 / Math.PI)
                   + "\n" + Loc.Format("Frame.Scanner", 1000 * Frame.T.X, 1000 * Frame.T.Y, 1000 * Frame.T.Z);
        }
    }

    // ---------------- Commands ----------------

    public async Task StraightenAsync()
    {
        if (!CanExport) return;
        var cloud = Cloud!;
        Begin("Status.Straightening");
        try
        {
            if (await Task.Run(() => Straightener.Find(cloud)) is { } s)
            {
                MoveBy(s.Rotation);
                End(s.Walls ? "Status.Straightened" : "Status.LevelledOnly", s.TiltDegrees, s.TurnDegrees);
            }
            else
            {
                End("Status.Ready");
                SetError("Error.NoLevelSurfaces");
            }
        }
        catch (Exception e) { Fail("Error.Straighten", e); }
    }

    public void TurnQuarter()
    {
        if (!CanExport) return;
        MoveBy(Straightener.Turn(90));
        SetStatus("Status.Turned", 90.0);
    }

    public void ResetFrame()
    {
        if (!CanExport || !IsFrameChanged) return;
        MoveBy(Frame.Inverse(), RigidTransform.Identity);
        SetStatus("Status.FrameReset");
    }

    public void Undo()
    {
        if (!CanExport || !_undo.TryPop(out var previous)) return;
        Apply(previous * Frame.Inverse(), previous);
        SetStatus("Status.Undone");
    }

    // ---------------- Clicks ----------------

    private PickMode _pick;
    public PickMode Pick
    {
        get => _pick;
        set
        {
            if (value != PickMode.None && !CanExport || value == _pick) return;
            _pick = value;
            if (IsMeasure(value)) _lastMeasure = value;
            SetFirstClick(null);
            foreach (string name in (string[])[nameof(Pick), nameof(PickFloor), nameof(PickWall), nameof(PickOrigin), nameof(PickOriginX),
                                               nameof(PickOriginY), nameof(PickOriginZ), nameof(IsMeasuring), nameof(MeasureAcross),
                                               nameof(MeasureSurfaces), nameof(MeasurePoints)]) Changed(name);
            ShowPickHelp();
        }
    }

    private void ShowPickHelp() => SetStatus(_pick switch
    {
        PickMode.None => "Status.Ready", PickMode.Floor => "Pick.Floor", PickMode.Wall => "Pick.Wall", PickMode.Origin => "Pick.Origin",
        PickMode.MeasureAcross => "Pick.Across", PickMode.MeasureSurfaces => "Pick.FirstSurface", PickMode.MeasurePoints => "Pick.FirstPoint",
        _ => "Pick.OriginAxis",
    }, _pick is PickMode.OriginX ? "X" : _pick is PickMode.OriginY ? "Y" : "Z");

    // One toggle button each: checking one unchecks the others.
    public bool PickFloor { get => _pick == PickMode.Floor; set => Toggle(PickMode.Floor, value); }
    public bool PickWall { get => _pick == PickMode.Wall; set => Toggle(PickMode.Wall, value); }
    public bool PickOrigin { get => _pick == PickMode.Origin; set => Toggle(PickMode.Origin, value); }
    public bool PickOriginX { get => _pick == PickMode.OriginX; set => Toggle(PickMode.OriginX, value); }
    public bool PickOriginY { get => _pick == PickMode.OriginY; set => Toggle(PickMode.OriginY, value); }
    public bool PickOriginZ { get => _pick == PickMode.OriginZ; set => Toggle(PickMode.OriginZ, value); }

    private void Toggle(PickMode mode, bool on)
    {
        if (on) Pick = mode;
        else if (_pick == mode) Pick = PickMode.None;
    }

    /// <summary>A click on a point of the cloud. When the place does not suit, the command stays on for another try.</summary>
    public void Picked(int index)
    {
        if (_pick == PickMode.None || !CanExport) return;
        if (IsMeasure(_pick)) { Measure(index); return; }
        var mode = _pick;
        var plane = SurfacePlane.FitAt(Cloud!, Cloud![index]);
        if (mode is PickMode.Floor or PickMode.Wall)
        {
            if (plane is not { } p) { SetError("Error.NotFlat"); return; }
            if (mode == PickMode.Floor)
            {
                if (Math.Abs(p.Normal.Z) < LevelCos) { SetError("Error.NotLevel"); return; }
                var level = Straightener.Level(p.Normal);
                MoveBy(level);
                Finish("Status.Levelled", level.AngleDegrees);
            }
            else
            {
                if (Math.Abs(p.Normal.Z) > LevelCos) { SetError("Error.NotWall"); return; }
                double turn = Straightener.TurnToAxis(p.Normal);
                MoveBy(Straightener.Turn(turn));
                Finish("Status.Turned", turn);
            }
            return;
        }

        // On a flat surface its plane is used and not the noise of a single point.
        var at = Cloud[index];
        if (mode == PickMode.Origin) at = plane?.Point ?? at;
        else
        {
            int axis = mode - PickMode.OriginX;
            if (plane is { } p && Math.Abs(p.Normal[axis]) > FacingCos) at = p.Point;
            at = Vec3.Zero.With(axis, at[axis]);
        }
        MoveBy(RigidTransform.Identity with { T = -at });
        Finish(mode == PickMode.Origin ? "Status.OriginSet" : "Status.OriginAxisSet", mode.ToString()[^1]);

        void Finish(string key, params object?[] arguments)
        {
            Pick = PickMode.None;
            SetStatus(key, arguments);
        }
    }

    // ---------------- Moving ----------------

    private void MoveBy(RigidTransform change) => MoveBy(change, change * Frame);

    private void MoveBy(RigidTransform change, RigidTransform frame)
    {
        _undo.Push(Frame);
        Apply(change, frame);
    }

    private void Apply(RigidTransform change, RigidTransform frame)
    {
        Frame = frame;
        Cloud = Scan!.Moved(frame).Merged();
        if (IsCropped) _cropBox = Rounded(_cropBox.Following(change));
        MoveMeasurements(change);
        CloudMoved?.Invoke(change);
        CropChanged();
        foreach (string name in (string[])[nameof(Frame), nameof(FrameText), nameof(CanUndo), nameof(IsFrameChanged)]) Changed(name);
    }

    private void ForgetFrame()
    {
        Frame = RigidTransform.Identity;
        _undo.Clear();
        _pick = PickMode.None;
        _measured.Clear();
        _firstClick = null;
    }
}

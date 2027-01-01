using System.Diagnostics;
using Avalonia.Input;
using Avalonia.Threading;
using PointPrep.Core.Geometry;

namespace PointPrep.Viewer;

/// <summary>
/// Inside the cloud: the viewer stands in a room and looks around, instead of turning the cloud from outside. Left drag looks
/// around, the wheel goes where the viewer looks, and keys walk on the level. Walls do not stop the viewer.
/// </summary>
public sealed partial class PointCloudView
{
    private const double WalkSpeed = 1.5, WheelStep = 0.25; // metres per second, metres

    private readonly HashSet<Key> _walkKeys = [];
    private DispatcherTimer? _walk;
    private long _walkedAt;

    public bool Inside => _camera.Inside;
    public event Action? InsideChanged;

    /// <summary>Where the viewer is, and the middle of the view from outside.</summary>
    public Vec3 Eye => OrbitCamera.ToVec3(_camera.Eye);
    public Vec3 Target => OrbitCamera.ToVec3(_camera.Target);

    /// <summary>Goes inside to the given place, or there from another one. Looks in the same direction as before.</summary>
    public void Enter(Vec3 place)
    {
        bool entered = !Inside;
        CancelDrag();
        _orbiting = true; // a button that is down now was not pressed in the new view: its release picks nothing
        _fitPending = false;
        _camera.Enter(place);
        RefreshHover();
        Focus(); // the keys belong to the view at once
        RequestNextFrameRendering();
        if (entered) InsideChanged?.Invoke();
    }

    /// <summary>Back to the view from outside as it was. False when not inside.</summary>
    public bool Leave()
    {
        if (!Inside) return false;
        CancelDrag();
        _orbiting = true;
        StopWalking();
        _camera.Leave();
        RefreshHover();
        RequestNextFrameRendering();
        InsideChanged?.Invoke();
        return true;
    }

    private static (int Forward, int Right) Direction(Key key) => key switch
    {
        Key.W or Key.Up => (1, 0),
        Key.S or Key.Down => (-1, 0),
        Key.D or Key.Right => (0, 1),
        Key.A or Key.Left => (0, -1),
        _ => default,
    };

    /// <summary>W, A, S, D and the arrow keys walk while they are held. False when the key does nothing here.</summary>
    public bool WalkKey(Key key, bool down)
    {
        if (!down) return _walkKeys.Remove(key);
        if (!Inside || Direction(key) == default) return false;
        if (_drag != null) return true; // the grip would jump
        _walkKeys.Add(key);
        if (_walk == null)
        {
            _walk = new(DispatcherPriority.Input) { Interval = TimeSpan.FromMilliseconds(8) };
            _walk.Tick += (_, _) => Walk();
        }
        if (_walk.IsEnabled) return true;
        _walkedAt = Stopwatch.GetTimestamp();
        _walk.Start();
        return true;
    }

    /// <summary>The releases of the keys do not come here when the window loses the keyboard.</summary>
    public void StopWalking()
    {
        _walkKeys.Clear();
        _walk?.Stop();
    }

    private void Walk()
    {
        if (_walkKeys.Count == 0)
        {
            _walk!.Stop();
            RefreshHover();
            return;
        }
        // By the clock, so the speed is the same with any cloud; a long pause is not a leap.
        long now = Stopwatch.GetTimestamp();
        double seconds = Math.Min(0.1, Stopwatch.GetElapsedTime(_walkedAt, now).TotalSeconds);
        _walkedAt = now;
        var (forward, right) = (0, 0);
        foreach (var key in _walkKeys)
        {
            var d = Direction(key);
            (forward, right) = (forward + d.Forward, right + d.Right);
        }
        (forward, right) = (Math.Sign(forward), Math.Sign(right));
        if (forward == 0 && right == 0) return;
        double step = WalkSpeed * seconds / Math.Sqrt(forward * forward + right * right);
        _camera.Walk(forward * step, right * step);
        ClearHover();
        RequestNextFrameRendering();
    }

    // ---------------- Near points ----------------

    private const double LargestPoint = 8;

    /// <summary>Distance between the points of the cloud in metres: near ones are drawn so large that a surface has no holes.</summary>
    public double PointSpacing { get; set; } = 0.005;

    /// <summary>Size of a point in pixels at a distance of one metre; zero outside, where all are of the same size.</summary>
    private double PointGrowth => Inside ? 1.4 * PointSpacing * _pointSize / 2 * _camera.PixelsPerMetre(Bounds.Height) : 0;
}

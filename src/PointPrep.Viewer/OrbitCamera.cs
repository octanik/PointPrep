using System.Numerics;
using PointPrep.Core.Geometry;

namespace PointPrep.Viewer;

/// <summary>A ray in the scene; <see cref="Direction"/> has unit length.</summary>
public readonly record struct ViewRay(Vec3 Origin, Vec3 Direction);

/// <summary>
/// Orbit camera, Z up. In the orthographic projection the visible height equals that of the perspective projection at the
/// target, so switching does not jump and zooming works the same way. Screen coordinates start at the top left corner.
/// Inside the cloud the eye stays where it is when the view turns, and the target goes around it.
/// </summary>
public sealed class OrbitCamera
{
    private const float InsideDistance = 3;
    /// <summary>A wider view inside: more than one wall of a room fits in it.</summary>
    private float HalfFov => Inside ? MathF.PI / 6 : MathF.PI / 8;

    public Vector3 Target;
    public float Distance = 5;
    public float Yaw = -0.8f, Pitch = 0.6f;
    /// <summary>Never inside, but remembered for the view from outside.</summary>
    public bool Orthographic { get => field && !Inside; set; }
    /// <summary>Half the diagonal of the scene: depth range of the orthographic projection.</summary>
    public float SceneRadius = 10;

    private Vector3 TowardViewer => new(MathF.Cos(Pitch) * MathF.Cos(Yaw), MathF.Cos(Pitch) * MathF.Sin(Yaw), MathF.Sin(Pitch));
    public Vector3 Eye => Target + Distance * TowardViewer;
    public Vector3 Forward => -TowardViewer;
    // From the angles, not from Z: also defined when looking straight down.
    private Vector3 Up => new(-MathF.Sin(Pitch) * MathF.Cos(Yaw), -MathF.Sin(Pitch) * MathF.Sin(Yaw), MathF.Cos(Pitch));
    private Vector3 Right => new(-MathF.Sin(Yaw), MathF.Cos(Yaw), 0);

    /// <summary>From the scene to the camera without moving: X right, Y up, Z towards the viewer.</summary>
    public Matrix4x4 Rotation => Matrix4x4.CreateLookAt(Vector3.Zero, Forward, Up);

    /// <summary>Row vector convention; OpenGL reads the same memory as its column vector matrix.</summary>
    public Matrix4x4 ViewProjection(double width, double height)
    {
        float aspect = (float)(width / Math.Max(1, height));
        var view = Matrix4x4.CreateLookAt(Eye, Target, Up);
        if (!Orthographic)
            return view * Matrix4x4.CreatePerspectiveFieldOfView(2 * HalfFov, aspect, Distance * 0.01f, Distance * 100);
        float h = 2 * Distance * MathF.Tan(HalfFov), depth = 2 * SceneRadius + Distance;
        // The near plane is behind the camera: the whole cloud stays visible however close the zoom is.
        return view * Matrix4x4.CreateOrthographic(h * aspect, h, -depth, depth + Distance);
    }

    public ViewRay Ray(double x, double y, double width, double height)
    {
        float t = MathF.Tan(HalfFov), h = (float)Math.Max(1, height);
        float right = (float)(2 * x - width) / h * t, up = (float)(height - 2 * y) / h * t;
        var offset = Right * right + Up * up;
        return Orthographic
            ? new(ToVec3(Eye + offset * Distance), ToVec3(Forward))
            : new(ToVec3(Eye), ToVec3(Vector3.Normalize(Forward + offset)));
    }

    /// <summary>Null when the point is behind the camera.</summary>
    public (double X, double Y)? Project(Vec3 p, double width, double height)
    {
        var v = Vector4.Transform(new Vector4((float)p.X, (float)p.Y, (float)p.Z, 1), ViewProjection(width, height));
        return v.W <= 0 ? null : ((v.X / v.W * 0.5 + 0.5) * width, (0.5 - v.Y / v.W * 0.5) * height);
    }

    /// <summary>A line on the screen; the part behind the camera is cut off. Null when all of it is there.</summary>
    public ((double X, double Y) From, (double X, double Y) To)? Project(Vec3 a, Vec3 b, double width, double height)
    {
        var matrix = ViewProjection(width, height);
        var p = Vector4.Transform(new Vector4(ToVector3(a), 1), matrix);
        var q = Vector4.Transform(new Vector4(ToVector3(b), 1), matrix);
        float near = Orthographic ? 0.5f : Distance * 0.01f;
        if (p.W < near && q.W < near) return null;
        if (p.W < near) p = Vector4.Lerp(p, q, (near - p.W) / (q.W - p.W));
        else if (q.W < near) q = Vector4.Lerp(q, p, (near - q.W) / (p.W - q.W));
        return (Screen(p), Screen(q));
        (double, double) Screen(Vector4 v) => ((v.X / v.W * 0.5 + 0.5) * width, (0.5 - v.Y / v.W * 0.5) * height);
    }

    // ---------------- Inside ----------------

    public bool Inside { get; private set; }
    private (Vector3 Target, float Distance, float Yaw, float Pitch) _outside;

    /// <summary>Stands in the given place. From outside the view is levelled and keeps its compass direction.</summary>
    public void Enter(Vec3 eye)
    {
        if (!Inside) (_outside, Inside, Distance, Pitch) = ((Target, Distance, Yaw, Pitch), true, InsideDistance, 0);
        StandAt(ToVector3(eye));
    }

    /// <summary>Back to the view from outside.</summary>
    public void Leave()
    {
        if (Inside) (Inside, (Target, Distance, Yaw, Pitch)) = (false, _outside);
    }

    private void StandAt(Vector3 eye) => Target = eye - Distance * TowardViewer;

    /// <summary>Turns the head: what was under the mouse stays there.</summary>
    public void Look(double dx, double dy, double height)
    {
        var eye = Eye;
        float perPixel = 1 / (float)PixelsPerMetre(height);
        Yaw += (float)dx * perPixel;
        Pitch = Math.Clamp(Pitch - (float)dy * perPixel, -MathF.PI / 2, MathF.PI / 2);
        StandAt(eye);
    }

    /// <summary>In metres on the level, also when the viewer looks up or down.</summary>
    public void Walk(double forward, double right) =>
        Target += new Vector3(-MathF.Cos(Yaw), -MathF.Sin(Yaw), 0) * (float)forward + Right * (float)right;

    /// <summary>In metres towards what is in the middle of the view.</summary>
    public void Approach(double metres) => Target += Forward * (float)metres;

    /// <summary>Size on the screen of a metre that is a metre away, in perspective.</summary>
    public double PixelsPerMetre(double height) => Math.Max(1, height) / (2 * MathF.Tan(HalfFov));

    // ---------------- Moving ----------------

    public void Orbit(double dx, double dy)
    {
        Yaw -= (float)dx * 0.008f;
        Pitch = Math.Clamp(Pitch + (float)dy * 0.008f, -MathF.PI / 2, MathF.PI / 2);
    }

    public void Pan(double dx, double dy, double height) =>
        Target += (Up * (float)dy - Right * (float)dx) * (2 * Distance * MathF.Tan(HalfFov) / (float)Math.Max(1, height));

    public void Zoom(double steps) => Distance = Math.Clamp(Distance * MathF.Pow(0.85f, (float)steps), 0.01f, 10000);

    /// <summary>Straight down: the front (−Y) is at the bottom of the screen.</summary>
    public void LookFrom(Vec3 towardViewer)
    {
        var eye = Eye;
        double horizontal = Math.Sqrt(towardViewer.X * towardViewer.X + towardViewer.Y * towardViewer.Y);
        Pitch = (float)Math.Atan2(towardViewer.Z, horizontal);
        Yaw = horizontal < 1e-6 ? -MathF.PI / 2 : (float)Math.Atan2(towardViewer.Y, towardViewer.X);
        if (Inside) StandAt(eye);
    }

    /// <summary>The scene was moved: the same spot stays in the middle of the view. Inside the viewer also turns with the scene.</summary>
    public void Follow(RigidTransform change)
    {
        if (!Inside)
        {
            Target = Moved(Target);
            return;
        }
        _outside.Target = Moved(_outside.Target);
        var eye = Moved(Eye);
        // The gaze follows exactly, and up stays up. Straight down has no compass direction: there it comes from what is to the right.
        Vec3 right = change.Rotate(ToVec3(Right)), toward = change.Rotate(ToVec3(TowardViewer));
        double level = Math.Sqrt(toward.X * toward.X + toward.Y * toward.Y);
        (Yaw, Pitch) = ((float)(level < 1e-3 ? Math.Atan2(-right.X, right.Y) : Math.Atan2(toward.Y, toward.X)), (float)Math.Atan2(toward.Z, level));
        StandAt(eye);

        Vector3 Moved(Vector3 p) => ToVector3(change.Apply(ToVec3(p)));
    }

    public void Fit(Box3 box, double width, double height)
    {
        float radius = Math.Max(0.05f, (float)box.Size.Length / 2);
        double narrow = Math.Min(1, width / Math.Max(1, height));
        Target = ToVector3(box.Center);
        Distance = (float)(radius / Math.Sin(HalfFov) / Math.Max(0.2, narrow));
    }

    public static Vector3 ToVector3(Vec3 v) => new((float)v.X, (float)v.Y, (float)v.Z);
    public static Vec3 ToVec3(Vector3 v) => new(v.X, v.Y, v.Z);
}

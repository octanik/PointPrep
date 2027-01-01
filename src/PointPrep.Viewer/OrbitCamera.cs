using System.Numerics;
using PointPrep.Core.Geometry;

namespace PointPrep.Viewer;

/// <summary>A ray in the scene; <see cref="Direction"/> has unit length.</summary>
public readonly record struct ViewRay(Vec3 Origin, Vec3 Direction);

/// <summary>
/// Orbit camera, Z up. In the orthographic projection the visible height equals that of the perspective projection at the
/// target, so switching does not jump and zooming works the same way. Screen coordinates start at the top left corner.
/// </summary>
public sealed class OrbitCamera
{
    private const float HalfFov = MathF.PI / 8;

    public Vector3 Target;
    public float Distance = 5;
    public float Yaw = -0.8f, Pitch = 0.6f;
    public bool Orthographic;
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
        double horizontal = Math.Sqrt(towardViewer.X * towardViewer.X + towardViewer.Y * towardViewer.Y);
        Pitch = (float)Math.Atan2(towardViewer.Z, horizontal);
        Yaw = horizontal < 1e-6 ? -MathF.PI / 2 : (float)Math.Atan2(towardViewer.Y, towardViewer.X);
    }

    /// <summary>The scene was moved: the same spot stays in the middle of the view.</summary>
    public void Follow(RigidTransform change) => Target = ToVector3(change.Apply(ToVec3(Target)));

    public void Fit(Box3 box, double width, double height)
    {
        float radius = Math.Max(0.05f, (float)box.Size.Length / 2);
        double narrow = Math.Min(1, width / Math.Max(1, height));
        Target = ToVector3(box.Center);
        Distance = (float)(radius / Math.Sin(HalfFov) / Math.Max(0.2, narrow));
    }

    public static Vector3 ToVector3(Vec3 v) => new((float)v.X, (float)v.Y, (float)v.Z);
    private static Vec3 ToVec3(Vector3 v) => new(v.X, v.Y, v.Z);
}

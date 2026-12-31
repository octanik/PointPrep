using System.Text.Json;
using PointPrep.Core.Geometry;

namespace PointPrep.Scanner;

/// <summary>
/// Fisheye camera (Kannala–Brandt, four coefficients) and its place in the scanner head at angle 0.
/// Pixels refer to the full resolution photo.
/// </summary>
public sealed record Camera(double Fx, double Fy, double Cx, double Cy, double[] K, RigidTransform Mount)
{
    /// <summary>Pixel of a point given in camera coordinates (Z forward, Y down).</summary>
    public (double U, double V) Project(Vec3 p)
    {
        double r = Math.Sqrt(p.X * p.X + p.Y * p.Y);
        if (r < 1e-12) return (Cx, Cy);
        double a = Math.Atan2(r, p.Z), q = a * a;
        double d = a * (1 + q * (K[0] + q * (K[1] + q * (K[2] + q * K[3])))) / r;
        return (Fx * d * p.X + Cx, Fy * d * p.Y + Cy);
    }
}

/// <summary>Factory calibration of the scanner (calibration/calib.json).</summary>
/// <param name="lidar">Lidar to the head frame at angle 0; null when the file does not have it.</param>
public sealed class Calibration(IReadOnlyDictionary<string, Camera> cameras, RigidTransform? lidar = null)
{
    /// <summary>Station frame (Z up) to the frame the camera mounts refer to: (x, y, z) → (y, −z, −x).</summary>
    public static readonly RigidTransform StationToHead = new(new(0, 1, 0), new(0, 0, -1), new(-1, 0, 0), Vec3.Zero);

    public IReadOnlyDictionary<string, Camera> Cameras { get; } = cameras;
    public RigidTransform? Lidar { get; } = lidar;

    /// <summary>
    /// Station frame to camera frame for a photo. The head turns about the vertical axis, so one factory mount per camera
    /// and the head angle are enough.
    /// </summary>
    public RigidTransform StationToCamera(Photo photo)
    {
        var turn = RigidTransform.FromRotationVector(new(0, photo.Angle * Math.PI / 180, 0), Vec3.Zero);
        return (turn * Cameras[photo.Camera].Mount).Inverse() * StationToHead;
    }

    public static Calibration Read(string path)
    {
        try
        {
            using var json = JsonDocument.Parse(File.ReadAllBytes(path));
            var cameras = new Dictionary<string, Camera>(StringComparer.OrdinalIgnoreCase);
            foreach (var camera in json.RootElement.GetProperty("camera_info").EnumerateObject())
            {
                var k = Numbers(camera.Value.GetProperty("K"));
                var c = Numbers(camera.Value.GetProperty("coeff"));
                if (k.Length != 9 || c.Length != 4) throw new InvalidDataException($"camera '{camera.Name}' has an unknown model.");
                var mount = json.RootElement.GetProperty("out_put").GetProperty(camera.Name).GetProperty("transform_matrix");
                cameras[camera.Name] = new Camera(k[0], k[4], k[2], k[5], c, RigidTransform.FromMatrix(Numbers(mount)));
            }
            return new Calibration(cameras, ReadLidar(json.RootElement));
        }
        catch (Exception e) when (e is JsonException or KeyNotFoundException or InvalidOperationException or InvalidDataException)
        {
            throw new InvalidDataException($"{Path.GetFileName(path)}: {e.Message}", e);
        }
    }

    /// <summary>Only the raw data needs this, so bad values must not stop the rest: they mean null.</summary>
    private static RigidTransform? ReadLidar(JsonElement root)
    {
        if (Vector("theta_vec") is not { } r || Vector("trans_vec") is not { } t || r.Length > Math.PI || t.Length > 1) return null;
        // Turned about X first, then Y and Z.
        RigidTransform About(int axis) => RigidTransform.FromRotationVector(Vec3.Unit(axis) * r[axis], Vec3.Zero);
        return (About(2) * About(1) * About(0)) with { T = t };

        Vec3? Vector(string name)
        {
            if (!root.TryGetProperty(name, out var e) || e.ValueKind != JsonValueKind.Array || e.GetArrayLength() != 3) return null;
            var v = new double[3];
            for (int k = 0; k < 3; k++)
                if (e[k].ValueKind != JsonValueKind.Number || !e[k].TryGetDouble(out v[k]) || !double.IsFinite(v[k])) return null;
            return new(v[0], v[1], v[2]);
        }
    }

    private static double[] Numbers(JsonElement e) =>
        e.ValueKind == JsonValueKind.Array ? e.EnumerateArray().SelectMany(Numbers).ToArray() : [e.GetDouble()];
}

using System.Numerics;
using PointPrep.Core;
using PointPrep.Core.Geometry;

namespace PointPrep.Viewer;

/// <summary>
/// Grid on the floor: at the lowest point of the cloud, or at Z = 0 without one. The lines are at round coordinates, so the
/// grid also shows distances and where the origin is.
/// </summary>
public static class FloorGrid
{
    public static readonly Vector3 MinorColor = new(0.21f, 0.21f, 0.21f), MajorColor = new(0.28f, 0.28f, 0.28f);

    /// <summary>
    /// Pairs of vertices (position and colour, 6 floats). The distance between the major lines is a power of ten that gives
    /// about 4 to 40 of them over the area; there are ten minor ones to each.
    /// </summary>
    /// <param name="bounds">The area to cover; not used without a cloud.</param>
    public static float[] Build(PointCloud? cloud, Box3 bounds)
    {
        double z = 0;
        if (cloud is { Count: > 0 }) z = LowestZ(cloud);
        else bounds = new(new(-10, -10, 0), new(10, 10, 0));

        double major = Math.Pow(10, Math.Ceiling(Math.Log10(Math.Max(2, Math.Max(bounds.Size.X, bounds.Size.Y)) / 40)));
        // One major line more on every side.
        var (x0, x1) = ((int)Math.Floor(bounds.Min.X / major) - 1, (int)Math.Ceiling(bounds.Max.X / major) + 1);
        var (y0, y1) = ((int)Math.Floor(bounds.Min.Y / major) - 1, (int)Math.Ceiling(bounds.Max.Y / major) + 1);

        var lines = new List<float>();
        for (int i = 10 * x0; i <= 10 * x1; i++) Line(i, new(i * major / 10, y0 * major, z), new(i * major / 10, y1 * major, z));
        for (int i = 10 * y0; i <= 10 * y1; i++) Line(i, new(x0 * major, i * major / 10, z), new(x1 * major, i * major / 10, z));
        return [.. lines];

        void Line(int i, Vec3 a, Vec3 b)
        {
            var c = i % 10 == 0 ? MajorColor : MinorColor;
            foreach (var p in (Vec3[])[a, b]) lines.AddRange([(float)p.X, (float)p.Y, (float)p.Z, c.X, c.Y, c.Z]);
        }
    }

    /// <summary>A thousandth of the points may be lower: a few stray points under the floor do not take the grid there.</summary>
    private static double LowestZ(PointCloud cloud)
    {
        int step = Math.Max(1, cloud.Count / 200_000);
        var values = new List<float>(cloud.Count / step + 1);
        for (int i = 0; i < cloud.Count; i += step) values.Add(cloud.Xyz[3 * i + 2]);
        values.Sort();
        return values[values.Count / 1000];
    }
}

using System.Numerics;
using PointPrep.Core;
using PointPrep.Core.Geometry;

namespace PointPrep.Viewer;

/// <summary>Finds the point under the mouse by projecting every point; quick enough for some tens of millions.</summary>
public static class PointPicker
{
    // Pixels. A point only covers what is right behind it, so a wider circle is used only when the narrower one is empty:
    // otherwise an edge or a stray point beside the cursor would win over the surface that is seen under it.
    private static readonly float[] Radii = [2, 4, 7];

    /// <summary>
    /// The point nearest to the viewer under the mouse, or -1. Points outside <paramref name="crop"/> are not visible and are
    /// not picked either.
    /// </summary>
    /// <param name="size">Pixels: a point covers what is behind it as it does on the screen.</param>
    /// <param name="growth">Size in pixels of a point at a distance of one metre when near points are drawn larger.</param>
    /// <param name="largest">Pixels; the points grow no larger than this.</param>
    public static int Pick(PointCloud cloud, Matrix4x4 viewProjection, double width, double height, double x, double y, Box3? crop,
                           double size = 0, double growth = 0, double largest = 0)
    {
        var xyz = cloud.Xyz;
        // Compared in clip space, so most of the points need no division.
        float cx = (float)(2 * x / width - 1), cy = (float)(1 - 2 * y / height), kx = (float)(width / 2), ky = (float)(height / 2);
        float least = (float)(size / 2), half = (float)(growth / 2), most = (float)(largest / 2);
        var best = Empty();
        Parallel.ForEach(System.Collections.Concurrent.Partitioner.Create(0, Math.Max(1, cloud.Count)), Empty, (range, _, local) =>
        {
            for (int i = range.Item1; i < Math.Min(range.Item2, cloud.Count); i++)
            {
                float px = xyz[3 * i], py = xyz[3 * i + 1], pz = xyz[3 * i + 2];
                var v = Vector4.Transform(new Vector4(px, py, pz, 1), viewProjection);
                if (v.W <= 0) continue;
                float dx = (v.X - cx * v.W) * kx, dy = (v.Y - cy * v.W) * ky, d2 = dx * dx + dy * dy, w2 = v.W * v.W;
                bool covers = Math.Max(Math.Abs(dx), Math.Abs(dy)) < Math.Max(least * v.W, Math.Min(half, most * v.W)); // as in the shader
                if (!covers && d2 > Radii[^1] * Radii[^1] * w2) continue;
                float depth = v.Z / v.W;
                if (depth is < -1 or > 1 || crop is { } box && !box.Contains(px, py, pz)) continue;
                int ring = 0;
                while (!covers && d2 > Radii[ring] * Radii[ring] * w2) ring++;
                if (depth < local[ring].Depth) local[ring] = (i, depth);
            }
            return local;
        }, local =>
        {
            lock (best)
                for (int r = 0; r < best.Length; r++)
                    if (local[r].Depth < best[r].Depth) best[r] = local[r];
        });
        foreach (var (index, _) in best)
            if (index >= 0) return index;
        return -1;
    }

    private static (int Index, float Depth)[] Empty() => Enumerable.Repeat((-1, float.MaxValue), Radii.Length).ToArray();
}

using PointPrep.Core.Geometry;

namespace PointPrep.Core;

/// <summary>
/// Turns a dense, noisy cloud measured from one place into an even and more accurate one. The noise of a scanner is almost only
/// in the distance, so every kept point is moved along its line of sight, onto a small plane fitted to the points around that
/// line. Slanted surfaces do not bend, and at an edge the surface behind is left out of the fit.
/// </summary>
public static class SurfaceThinner
{
    private const double Cell = 0.01, Gate = 0.015, SameSurface = 0.006;
    private const int Wanted = 24, Minimum = 5;
    // Radius around the line of sight. Small, because a curved surface is flattened by about radius² / (4 · its radius).
    private static readonly double[] Radii = [0.005, 0.007, 0.010, 0.014, 0.020];

    /// <param name="cloud">Points in the frame of the scanner: the origin is where they were measured from.</param>
    /// <param name="spacing">Distance between the kept points in metres.</param>
    public static PointCloud Thin(PointCloud cloud, double spacing)
    {
        var grid = new PointGrid(cloud.Xyz, Cell);
        int[] seeds = OnePerVoxel(cloud.Xyz, Enumerable.Range(0, cloud.Count).ToArray(), spacing);
        var xyz = new float[3 * seeds.Length];
        var intensity = new float[seeds.Length];
        Parallel.For(0, seeds.Length, () => new Neighbourhood([], []), (k, _, near) =>
        {
            var (point, value) = Fit(cloud, grid, cloud[seeds[k]], near);
            (xyz[3 * k], xyz[3 * k + 1], xyz[3 * k + 2]) = ((float)point.X, (float)point.Y, (float)point.Z);
            intensity[k] = value;
            return near;
        }, _ => { });

        // Seeds from the front and the back of the noise have met on the surface: one of them is enough.
        int[] good = Enumerable.Range(0, seeds.Length).Where(k => !float.IsNaN(xyz[3 * k])).ToArray();
        int[] kept = OnePerVoxel(xyz, good, spacing);
        return new PointCloud([.. kept.SelectMany(k => new[] { xyz[3 * k], xyz[3 * k + 1], xyz[3 * k + 2] })], [.. kept.Select(k => intensity[k])]);
    }

    /// <summary>Working memory of one thread. The points are kept as they are seen along the line of sight.</summary>
    private readonly record struct Neighbourhood(List<int> Found, List<(double U, double V, double Depth, float Intensity)> Points);

    private static (Vec3 Point, float Intensity) Fit(PointCloud cloud, PointGrid grid, Vec3 seed, Neighbourhood near)
    {
        var (found, points) = near;
        var nothing = (new Vec3(double.NaN, double.NaN, double.NaN), 0f);
        if (seed.Length < 1e-6) return nothing;
        var sight = seed.Normalized();
        var u = sight.Cross(Vec3.Unit(Math.Abs(sight.X) < 0.6 ? 0 : 1)).Normalized();
        var v = sight.Cross(u);
        (double Depth, float Intensity)? smaller = null;
        double a = 0, b = 0, c = 0;
        foreach (double radius in Radii)
        {
            found.Clear();
            // Twice the gate, because the seed itself may be far off the surface.
            var reach = new Vec3(Reach(sight.X), Reach(sight.Y), Reach(sight.Z));
            double Reach(double c) => 2 * Gate * Math.Abs(c) + radius * Math.Sqrt(Math.Max(0, 1 - c * c));
            grid.Collect(seed - reach, seed + reach, found);
            points.Clear();
            foreach (int i in found)
            {
                var p = cloud[i] - seed;
                double pu = p.Dot(u), pv = p.Dot(v), pd = p.Dot(sight);
                if (pu * pu + pv * pv <= radius * radius) points.Add((pu, pv, pd, cloud.Intensity[i]));
            }

            // Plane depth = a + b·u + c·v, refitted a few times with less weight for the points off it.
            // A wider circle starts from the narrower one.
            double sumW = 0, sumI = 0;
            int used = 0;
            for (int round = 0; round < 4; round++)
            {
                double gate = round == 0 && smaller == null ? 2 * Gate : Gate;
                double w0 = 0, wu = 0, wv = 0, wd = 0, uu = 0, uv = 0, vv = 0, ud = 0, vd = 0;
                (used, sumI) = (0, 0);
                foreach (var (pu, pv, pd, value) in points)
                {
                    double e = (pd - a - b * pu - c * pv) / gate;
                    if (Math.Abs(e) >= 1) continue;
                    double w = (1 - e * e) * (1 - e * e);
                    used++;
                    sumI += w * value;
                    w0 += w; wu += w * pu; wv += w * pv; wd += w * pd;
                    uu += w * pu * pu; uv += w * pu * pv; vv += w * pv * pv; ud += w * pu * pd; vd += w * pv * pd;
                }
                if (used < Minimum) break;
                sumW = w0;
                double mu = wu / w0, mv = wv / w0, md = wd / w0;
                uu = uu / w0 - mu * mu; uv = uv / w0 - mu * mv; vv = vv / w0 - mv * mv; ud = ud / w0 - mu * md; vd = vd / w0 - mv * md;
                double det = uu * vv - uv * uv, size = radius * radius;
                // The slope is damped: a row of points does not define a plane.
                double damp = 0.02 * size;
                det += damp * (uu + vv) + damp * damp;
                (b, c) = (((vv + damp) * ud - uv * vd) / det, ((uu + damp) * vd - uv * ud) / det);
                a = md - b * mu - c * mv;
            }
            if (used < Minimum)
            {
                (a, b, c) = (smaller?.Depth ?? 0, 0, 0);
                continue;
            }
            // Something thin with few points on it: a wider circle would move it to the surface behind.
            if (smaller is { } s && Math.Abs(a - s.Depth) > SameSurface) break;
            smaller = (a, (float)(sumI / sumW));
            if (used >= Wanted) break;
        }
        return smaller is { } fit && Math.Abs(fit.Depth) <= 2 * Gate ? (seed + sight * fit.Depth, fit.Intensity) : nothing;
    }

    /// <summary>Of the points in each voxel the one nearest to their mean.</summary>
    private static int[] OnePerVoxel(float[] xyz, int[] points, double size)
    {
        var keys = new long[points.Length];
        Parallel.For(0, points.Length, k => keys[k] = PointGrid.Key(xyz, points[k], size));
        var order = (int[])points.Clone();
        Array.Sort(keys, order);
        var result = new List<int>();
        for (int from = 0, to; from < order.Length; from = to)
        {
            double x = 0, y = 0, z = 0;
            for (to = from; to < order.Length && keys[to] == keys[from]; to++)
                (x, y, z) = (x + xyz[3 * order[to]], y + xyz[3 * order[to] + 1], z + xyz[3 * order[to] + 2]);
            var mean = new Vec3(x, y, z) / (to - from);
            double best = double.MaxValue;
            int nearest = -1;
            for (int k = from; k < to; k++)
            {
                int i = order[k];
                double d = (new Vec3(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]) - mean).LengthSquared;
                if (d < best || d == best && i < nearest) (best, nearest) = (d, i);
            }
            result.Add(nearest);
        }
        return [.. result];
    }
}

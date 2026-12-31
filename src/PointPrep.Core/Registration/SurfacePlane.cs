using PointPrep.Core.Geometry;

namespace PointPrep.Core.Registration;

/// <summary>A flat surface fitted around one point. The side the normal points to has no meaning.</summary>
/// <param name="Point">The seed moved onto the plane.</param>
/// <param name="Rms">Distance of the points from the plane in metres.</param>
public readonly record struct SurfacePlane(Vec3 Point, Vec3 Normal, double Rms)
{
    private const double MaxRoughness = 0.012, Outlier = 3.5, MinGate = 0.003;
    private const int MaxPoints = 20000, Rounds = 6;
    /// <summary>
    /// Growing steps: how far, how thick, and the cosine of the largest turn. The first small plane may have only some tens of
    /// noisy points and be more than 10 degrees off, so the next one may turn it a lot. After that a turn means another surface.
    /// </summary>
    private static readonly (double Radius, double Band, double Turn)[] Steps =
    [
        (0.08, 0.02, 0.94), (0.08, 0.02, 0.98), (0.15, 0.02, 0.996), (0.15, 0.015, 0.996), (0.4, 0.015, 0.996), (0.4, 0.012, 0.996),
        (1, 0.012, 0.996), (1, 0.01, 0.996), (2, 0.01, 0.996), (2, 0.01, 0.996),
    ];

    /// <summary>
    /// First a small neighbourhood, then as much of the same surface as there is up to 2 m away: the larger the area, the
    /// smaller the effect of noise on the direction. Null when the surroundings are not flat (an edge, clutter, too few points).
    /// </summary>
    /// <param name="minRadius">Null also when the surface does not reach this far.</param>
    /// <param name="maxRadius">Nothing farther away is used, for the shape at this very place.</param>
    public static SurfacePlane? FitAt(PointCloud cloud, Vec3 seed, double minRadius = 0, double maxRadius = 2)
    {
        double reached = 0;
        SurfacePlane? plane = null;
        foreach (double radius in (double[])[0.04, 0.08])
            if ((plane = Fit(cloud, seed, radius, null, 0)) != null) break;
        if (plane == null) return null;
        foreach (var (radius, band, turn) in Steps)
        {
            if (radius > maxRadius) break;
            // The surface ends or curves: keep what was found so far.
            if (Fit(cloud, seed, radius, plane, band) is not { } next || Math.Abs(next.Normal.Dot(plane.Value.Normal)) < turn) break;
            (plane, reached) = (next, radius);
        }
        return reached >= minRadius ? plane : null;
    }

    private static SurfacePlane? Fit(PointCloud cloud, Vec3 seed, double radius, SurfacePlane? near, double band)
    {
        var found = new List<int>();
        Parallel.ForEach(System.Collections.Concurrent.Partitioner.Create(0, Math.Max(1, cloud.Count)), () => new List<int>(), (range, _, mine) =>
        {
            for (int i = range.Item1; i < Math.Min(range.Item2, cloud.Count); i++)
            {
                if ((cloud[i] - seed).LengthSquared > radius * radius) continue;
                if (near is { } n && Math.Abs((cloud[i] - n.Point).Dot(n.Normal)) > band) continue;
                mine.Add(i);
            }
            return mine;
        }, mine => { lock (found) found.AddRange(mine); });
        found.Sort(); // the same result every time
        // A part of a large surface is as good as all of it.
        int step = Math.Max(1, found.Count / MaxPoints);
        var points = new Vec3[(found.Count + step - 1) / step];
        for (int k = 0; k < points.Length; k++) points[k] = cloud[found[k * step]] - seed;

        if (Fit(points, seed, radius, null, 0) is not { } plane) return null;
        if (near == null) return plane;
        // The band also catches the beginning of other surfaces at the corners, and they would turn a narrow surface. The noise of
        // the surface itself tells what belongs to it: the median does not mind that a part of the points is something else.
        var off = new double[points.Length];
        for (int round = 0; round < Rounds; round++)
        {
            for (int k = 0; k < points.Length; k++) off[k] = Math.Abs((points[k] + seed - plane.Point).Dot(plane.Normal));
            Array.Sort(off);
            double gate = Math.Clamp(Outlier * 1.4826 * off[off.Length / 2], MinGate, band);
            if (Fit(points, seed, radius, plane, gate) is not { } next) break;
            plane = next;
        }
        return plane;
    }

    /// <param name="points">Relative to the seed, which keeps the precision.</param>
    /// <param name="near">The weight falls to zero at <paramref name="gate"/> from this plane; null = all weigh the same.</param>
    private static SurfacePlane? Fit(Vec3[] points, Vec3 seed, double radius, SurfacePlane? near, double gate)
    {
        double c = 0, x = 0, y = 0, z = 0, xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
        int used = 0;
        foreach (var d in points)
        {
            double w = 1;
            if (near is { } n)
            {
                double e = (d + seed - n.Point).Dot(n.Normal) / gate;
                if (Math.Abs(e) >= 1) continue;
                w = (1 - e * e) * (1 - e * e);
            }
            used++;
            c += w; x += w * d.X; y += w * d.Y; z += w * d.Z;
            xx += w * d.X * d.X; xy += w * d.X * d.Y; xz += w * d.X * d.Z; yy += w * d.Y * d.Y; yz += w * d.Y * d.Z; zz += w * d.Z * d.Z;
        }
        if (used < 12) return null;
        var m = new Vec3(x, y, z) / c;
        (xx, xy, xz, yy, yz, zz) = (xx / c - m.X * m.X, xy / c - m.X * m.Y, xz / c - m.X * m.Z, yy / c - m.Y * m.Y, yz / c - m.Y * m.Z, zz / c - m.Z * m.Z);
        var (value, normal) = SurfaceNormals.SmallestEigen(xx, xy, xz, yy, yz, zz);
        value = Math.Max(value, 0);
        // The middle eigenvalue from the invariants: small for a line of points, which does not define a plane.
        double rest = xx + yy + zz - value, minors = xx * yy - xy * xy + xx * zz - xz * xz + yy * zz - yz * yz;
        double middle = (rest - Math.Sqrt(Math.Max(0, rest * rest - 4 * (minors - value * rest)))) / 2;
        double rms = Math.Sqrt(value);
        if (normal == Vec3.Zero || rms > MaxRoughness || middle < 9 * value || Math.Sqrt(middle) < 0.1 * radius) return null;
        return new(seed + normal * normal.Dot(m), normal, rms);
    }
}

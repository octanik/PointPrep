using PointPrep.Core.Geometry;

namespace PointPrep.Core.Registration;

/// <summary>A flat surface fitted around one point. The side the normal points to has no meaning.</summary>
/// <param name="Point">The seed moved onto the plane.</param>
/// <param name="Rms">Distance of the points from the plane in metres.</param>
public readonly record struct SurfacePlane(Vec3 Point, Vec3 Normal, double Rms)
{
    private const double MaxRoughness = 0.012;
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
        // Sums relative to the seed keep the precision.
        var total = new double[10];
        Parallel.ForEach(System.Collections.Concurrent.Partitioner.Create(0, cloud.Count), () => new double[10], (range, _, s) =>
        {
            for (int i = range.Item1; i < range.Item2; i++)
            {
                var d = cloud[i] - seed;
                if (d.LengthSquared > radius * radius) continue;
                if (near is { } n && Math.Abs((cloud[i] - n.Point).Dot(n.Normal)) > band) continue;
                s[0]++; s[1] += d.X; s[2] += d.Y; s[3] += d.Z;
                s[4] += d.X * d.X; s[5] += d.X * d.Y; s[6] += d.X * d.Z; s[7] += d.Y * d.Y; s[8] += d.Y * d.Z; s[9] += d.Z * d.Z;
            }
            return s;
        }, s => { lock (total) for (int k = 0; k < 10; k++) total[k] += s[k]; });

        double c = total[0];
        if (c < 12) return null;
        var m = new Vec3(total[1], total[2], total[3]) / c;
        double xx = total[4] / c - m.X * m.X, xy = total[5] / c - m.X * m.Y, xz = total[6] / c - m.X * m.Z,
               yy = total[7] / c - m.Y * m.Y, yz = total[8] / c - m.Y * m.Z, zz = total[9] / c - m.Z * m.Z;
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

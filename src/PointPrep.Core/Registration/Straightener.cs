using PointPrep.Core.Geometry;

namespace PointPrep.Core.Registration;

/// <param name="Rotation">About the origin.</param>
/// <param name="Walls">False when no main wall direction was found: the cloud is only levelled then.</param>
public readonly record struct Straightening(RigidTransform Rotation, double TiltDegrees, double TurnDegrees, bool Walls);

/// <summary>Rotations that make floors level and walls parallel to the axes. All of them act about the origin.</summary>
public static class Straightener
{
    private const double Voxel = 0.03;
    private const int MinSupport = 150; // voxels, about 0.15 m²

    /// <summary>
    /// From the surfaces of the whole cloud, which must be roughly level already (within 15 degrees). The vertical is the
    /// direction that is most parallel to the normals of floors, ceilings and table tops and most perpendicular to those of walls.
    /// Null when there are not enough horizontal surfaces.
    /// </summary>
    public static Straightening? Find(PointCloud cloud)
    {
        // Thinned, so that every square metre counts the same and not every point.
        var thin = Thin(cloud);
        var normals = SurfaceNormals.Estimate(thin, new KdTree(thin.Xyz)).Where(n => n != Vec3.Zero).ToArray();

        var up = Vec3.Unit(2);
        foreach (double limit in (double[])[15, 8, 4, 2.5, 2.5, 2.5])
        {
            double sin = Math.Sin(limit * Math.PI / 180), cos = Math.Cos(limit * Math.PI / 180);
            double xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
            int level = 0;
            foreach (var n in normals)
            {
                double d = Math.Abs(n.Dot(up));
                int w = d > cos ? -1 : d < sin ? 1 : 0;
                if (w < 0) level++;
                xx += w * n.X * n.X; xy += w * n.X * n.Y; xz += w * n.X * n.Z; yy += w * n.Y * n.Y; yz += w * n.Y * n.Z; zz += w * n.Z * n.Z;
            }
            if (level < MinSupport) return null;
            var (_, v) = SurfaceNormals.SmallestEigen(xx, xy, xz, yy, yz, zz);
            up = v.Z < 0 ? -v : v;
        }
        var tilt = Level(up);

        // Directions of the walls repeat every 90 degrees.
        var walls = normals.Select(tilt.Rotate).Where(n => Math.Abs(n.Z) < 0.06).Select(n => 4 * Math.Atan2(n.Y, n.X)).ToArray();
        double? turn = null;
        if (walls.Length >= MinSupport)
        {
            const int bins = 360;
            var histogram = new int[bins];
            foreach (double a in walls) histogram[Mod((int)Math.Floor(a / (2 * Math.PI) * bins), bins)]++;
            int peak = Enumerable.Range(0, bins).MaxBy(b => Enumerable.Range(-4, 9).Sum(k => histogram[Mod(b + k, bins)]));
            double angle = (peak + 0.5) / bins * 2 * Math.PI;
            int support = 0;
            foreach (double limit in (double[])[4, 2.5, 2.5, 2.5])
            {
                double s = 0;
                support = 0;
                foreach (double a in walls)
                {
                    double d = Math.IEEERemainder(a - angle, 2 * Math.PI);
                    if (Math.Abs(d) > 4 * limit * Math.PI / 180) continue;
                    s += d;
                    support++;
                }
                if (support > 0) angle += s / support;
            }
            // Evenly spread directions would put 5/90 of the walls inside the limits.
            if (support >= MinSupport && support > 0.2 * walls.Length) turn = -Math.IEEERemainder(angle, 2 * Math.PI) / 4;
        }
        var rough = turn is { } t ? Turn(t * 180 / Math.PI) * tilt : tilt;
        return Refine(thin, rough, turn != null);
    }

    /// <summary>
    /// Normals of single points are noisy and small slanted surfaces pull their mean, by up to half a degree. Planes fitted to
    /// large areas are accurate, so the final direction is the one most of them agree on. The seeds are spread evenly over the
    /// surfaces: the largest floor and the largest walls get the most votes.
    /// </summary>
    private static Straightening Refine(PointCloud thin, RigidTransform rough, bool walls)
    {
        const int seeds = 600;
        int step = Math.Max(1, thin.Count / seeds);
        var normals = Enumerable.Range(0, thin.Count / step).Select(i => SurfacePlane.FitAt(thin, thin[i * step], minRadius: 0.4))
            .OfType<SurfacePlane>().Select(p => rough.Rotate(p.Normal)).ToArray();

        var levels = normals.Where(n => Math.Abs(n.Z) > 0.9994).Select(n => n.Z < 0 ? -n : n).ToArray(); // within 2 degrees
        var level = Consensus(levels, (a, b) => (a - b).Length, 0.3 * Math.PI / 180) is { Length: > 0 } agreeing
            ? Level(agreeing.Aggregate(Vec3.Zero, (a, b) => a + b).Normalized()) : RigidTransform.Identity;

        var turns = !walls ? [] : normals.Select(level.Rotate).Where(n => Math.Abs(n.Z) < 0.05).Select(TurnToAxis).Where(d => Math.Abs(d) < 3).ToArray();
        double turn = Consensus(turns, (a, b) => Math.Abs(a - b), 0.3).DefaultIfEmpty(0).Average();

        // Split the result again into a tilt and a turn, for showing them.
        var rotation = Turn(turn) * level * rough;
        var tilt = Level(rotation.Inverse().Rotate(Vec3.Unit(2)));
        if (!walls) return new(tilt, tilt.AngleDegrees, 0, false); // no reason to turn at all
        var rest = rotation * tilt.Inverse();
        return new(rotation, tilt.AngleDegrees, Math.Atan2(rest.R1.X, rest.R0.X) * 180 / Math.PI, true);
    }

    /// <summary>The largest group of values within the tolerance of one of them.</summary>
    private static T[] Consensus<T>(T[] values, Func<T, T, double> distance, double tolerance) => values
        .Select(c => values.Where(v => distance(c, v) <= tolerance).ToArray()).MaxBy(g => g.Length) ?? [];

    /// <summary>The smallest rotation that makes the normal vertical (the surface level).</summary>
    public static RigidTransform Level(Vec3 normal)
    {
        var n = normal.Z < 0 ? -normal : normal;
        var axis = n.Cross(Vec3.Unit(2));
        return axis.Length < 1e-12 ? RigidTransform.Identity
            : RigidTransform.FromRotationVector(axis.Normalized() * Math.Atan2(axis.Length, n.Z), Vec3.Zero);
    }

    /// <summary>The smallest turn about Z that makes a wall parallel to the X or Y axis (at most 45 degrees).</summary>
    public static double TurnToAxis(Vec3 wallNormal) =>
        -Math.IEEERemainder(Math.Atan2(wallNormal.Y, wallNormal.X), Math.PI / 2) * 180 / Math.PI;

    /// <summary>Turn about Z, counterclockwise from above.</summary>
    public static RigidTransform Turn(double degrees)
    {
        // Exact for quarter turns: no rounding dust in the coordinates.
        double quarter = degrees / 90;
        if (quarter == Math.Round(quarter))
            return Mod((int)Math.Round(quarter), 4) switch
            {
                0 => RigidTransform.Identity,
                1 => new(new(0, -1, 0), new(1, 0, 0), new(0, 0, 1), Vec3.Zero),
                2 => new(new(-1, 0, 0), new(0, -1, 0), new(0, 0, 1), Vec3.Zero),
                _ => new(new(0, 1, 0), new(-1, 0, 0), new(0, 0, 1), Vec3.Zero),
            };
        return RigidTransform.FromRotationVector(Vec3.Unit(2) * (degrees * Math.PI / 180), Vec3.Zero);
    }

    /// <summary>One point, the mean, for every occupied voxel.</summary>
    private static PointCloud Thin(PointCloud cloud)
    {
        var cells = new Dictionary<(int, int, int), (Vec3 Sum, int N)>();
        for (int i = 0; i < cloud.Count; i++)
        {
            var p = cloud[i];
            var key = ((int)Math.Floor(p.X / Voxel), (int)Math.Floor(p.Y / Voxel), (int)Math.Floor(p.Z / Voxel));
            var (sum, n) = cells.GetValueOrDefault(key);
            cells[key] = (sum + p, n + 1);
        }
        var xyz = new float[3 * cells.Count];
        int k = 0;
        foreach (var (sum, n) in cells.Values)
        {
            (xyz[k], xyz[k + 1], xyz[k + 2]) = ((float)(sum.X / n), (float)(sum.Y / n), (float)(sum.Z / n));
            k += 3;
        }
        return new PointCloud(xyz, new float[cells.Count]);
    }

    private static int Mod(int a, int n) => (a % n + n) % n;
}

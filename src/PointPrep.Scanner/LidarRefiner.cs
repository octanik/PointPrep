using PointPrep.Core.Geometry;
using PointPrep.Core.Registration;

namespace PointPrep.Scanner;

/// <summary>What the factory calibration leaves out of the points the lidar reports.</summary>
/// <param name="Shift">Place of the beams along the spin axis of the lidar, metres.</param>
/// <param name="Elevation">Added to the angle of all beams above the scan plane, radians.</param>
public readonly record struct BeamCorrection(double Shift, double Elevation)
{
    public Vec3 Apply(Vec3 p)
    {
        double flat = Math.Sqrt(p.X * p.X + p.Y * p.Y);
        if (flat < 1e-9) return p with { Z = p.Z + Shift };
        var (sin, cos) = Math.SinCos(Elevation);
        double k = cos - sin * p.Z / flat;
        return new(k * p.X, k * p.Y, sin * flat + cos * p.Z + Shift);
    }
}

/// <param name="Patches">Flat pieces of surface that were used.</param>
/// <param name="Before">Distance between the two sightings of a surface with the factory calibration (90 % are better), metres.</param>
/// <param name="After">The same with the correction.</param>
public sealed record LidarRefinement(BeamCorrection Beam, int Patches, double Before, double After);

/// <summary>
/// Finds the correction from the scan itself. The head makes a full turn, so the lidar sees every surface twice: with the front
/// and with the back of its sweep. An error of the calibration moves the two in opposite directions, and a wall becomes two
/// walls. The correction is the one that brings them together, on hundreds of flat pieces in all directions.
/// </summary>
public sealed class LidarRefiner(RigidTransform lidar)
{
    private const double Cell = 0.16, Near = 0.3, Far = 5, MaxRoughness = 0.011, Scale = 0.005;
    private const int MaxSamples = 1_500_000, MinPoints = 80, MaxPoints = 400, MinSide = 20, MinPatches = 40, Rounds = 12;

    private readonly record struct Sample(Vec3 Point, double Sin, double Cos)
    {
        /// <summary>Which half of the sweep; the head turns about the Y axis of the lidar.</summary>
        public bool Front => Point.X > 0;
    }

    private readonly List<Sample[]> _patches = [];

    /// <summary>Picks the flat pieces that were seen with both halves of the sweep.</summary>
    public void Add(RawStation station)
    {
        var samples = station.Samples(MaxSamples).Where(s => s.Point.Length is > Near and < Far)
            .Select(s => new Sample(s.Point, Math.Sin(s.Angle), Math.Cos(s.Angle))).ToArray();
        var xyz = new float[3 * samples.Length];
        Parallel.For(0, samples.Length, i =>
        {
            var p = Place(samples[i], default);
            (xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]) = ((float)p.X, (float)p.Y, (float)p.Z);
        });
        var keys = new long[samples.Length];
        Parallel.For(0, keys.Length, i => keys[i] = PointGrid.Key(xyz, i, Cell));
        var order = Enumerable.Range(0, keys.Length).ToArray();
        Array.Sort(keys, order);
        var groups = new List<(int From, int To)>();
        for (int from = 0, to; from < keys.Length; from = to)
        {
            for (to = from + 1; to < keys.Length && keys[to] == keys[from]; to++) { }
            if (to - from >= MinPoints) groups.Add((from, to));
        }
        _patches.AddRange(groups.AsParallel().AsOrdered().Select(g =>
        {
            // Evenly over the whole group: it is in the order of time after sorting by equal keys only by chance.
            int n = Math.Min(MaxPoints, g.To - g.From);
            var part = Enumerable.Range(0, n).Select(k => samples[order[g.From + (int)((long)k * (g.To - g.From) / n)]]).ToArray();
            return Flat(part);
        }).OfType<Sample[]>());
    }

    /// <summary>Null when there are too few surfaces to tell.</summary>
    public LidarRefinement? Solve()
    {
        if (_patches.Count < MinPatches) return null;
        var beam = default(BeamCorrection);
        for (int round = 0; round < Rounds; round++)
        {
            // Every piece has a plane of its own, which is eliminated; two unknowns are left.
            var sums = _patches.AsParallel().Select(p => Equations(p, beam)).Aggregate(new double[7], (a, b) => a.Zip(b, (x, y) => x + y).ToArray());
            double a = sums[0], b = sums[1], c = sums[2], det = a * c - b * b;
            if (det < 1e-6 * a * c || a <= 0 || c <= 0) return null;
            beam = new(beam.Shift - (c * sums[3] - b * sums[4]) / det, beam.Elevation - (a * sums[4] - b * sums[3]) / det);
            // The points of a piece share their errors, so the pieces are counted and not the points.
            double share = sums[5] / sums[6] * MaxPoints;
            if (round == Rounds - 1 && (Math.Sqrt(share * c / det) > 0.002 || Math.Sqrt(share * a / det) > 0.002)) return null;
        }
        // Far more than an inaccurate calibration: something else is wrong.
        if (Math.Abs(beam.Shift) > 0.04 || Math.Abs(beam.Elevation) > 0.02) return null;
        double before = Gap(default), after = Gap(beam);
        return after < before ? new(beam, _patches.Count, before, after) : new(default, _patches.Count, before, before);
    }

    private Vec3 Place(Sample s, BeamCorrection beam) => Turn(s, lidar.Apply(beam.Apply(s.Point)));

    private static Vec3 Turn(Sample s, Vec3 p) => new(s.Cos * p.X + s.Sin * p.Z, p.Y, s.Cos * p.Z - s.Sin * p.X);

    /// <summary>The points on the plane, or null when the piece is not flat or was not seen twice.</summary>
    private Sample[]? Flat(Sample[] patch)
    {
        var points = patch.Select(s => Place(s, default)).ToArray();
        var weights = Enumerable.Repeat(1.0, points.Length).ToArray();
        foreach (double band in (double[])[0.04, 0.03, 0.025])
        {
            if (Plane(points, weights) is not { } f) return null;
            for (int i = 0; i < points.Length; i++) weights[i] = Math.Abs((points[i] - f.Center).Dot(f.Normal)) < band ? 1 : 0;
        }
        if (Plane(points, weights) is not { } plane || plane.Rms > MaxRoughness || plane.Width < 0.03) return null;
        var kept = patch.Where((_, i) => weights[i] > 0).ToArray();
        int front = kept.Count(s => s.Front);
        return kept.Length < 0.9 * patch.Length || Math.Min(front, kept.Length - front) < MinSide ? null : kept;
    }

    private static (Vec3 Center, Vec3 Normal, double Rms, double Width)? Plane(Vec3[] points, double[] weights)
    {
        double w = 0, xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
        var c = Vec3.Zero;
        for (int i = 0; i < points.Length; i++) (w, c) = (w + weights[i], c + points[i] * weights[i]);
        if (w < 10) return null;
        c /= w;
        for (int i = 0; i < points.Length; i++)
        {
            var d = points[i] - c;
            double k = weights[i] / w;
            xx += k * d.X * d.X; xy += k * d.X * d.Y; xz += k * d.X * d.Z; yy += k * d.Y * d.Y; yz += k * d.Y * d.Z; zz += k * d.Z * d.Z;
        }
        var (value, normal) = SurfaceNormals.SmallestEigen(xx, xy, xz, yy, yz, zz);
        if (normal == Vec3.Zero) return null;
        value = Math.Max(value, 0);
        double rest = xx + yy + zz - value, minors = xx * yy - xy * xy + xx * zz - xz * xz + yy * zz - yz * yz;
        double middle = (rest - Math.Sqrt(Math.Max(0, rest * rest - 4 * (minors - value * rest)))) / 2;
        return (c, normal, Math.Sqrt(value), Math.Sqrt(Math.Max(0, middle)));
    }

    /// <summary>Normal equations of one piece for shift and elevation: aa, ab, bb, ar, br, then the squared residuals and their weight.</summary>
    private double[] Equations(Sample[] patch, BeamCorrection beam)
    {
        const double step = 1e-4;
        var points = patch.Select(s => Place(s, beam)).ToArray();
        var weights = Enumerable.Repeat(1.0, points.Length).ToArray();
        (Vec3 Center, Vec3 Normal, double, double)? plane = null;
        for (int k = 0; k < 3; k++)
        {
            if ((plane = Plane(points, weights)) is not { } f) return new double[7];
            for (int i = 0; i < points.Length; i++)
            {
                double r = (points[i] - f.Center).Dot(f.Normal) / Scale;
                weights[i] = 1 / (1 + r * r);
            }
        }
        var (center, normal, _, _) = plane!.Value;
        var u = Vec3.Unit(Math.Abs(normal.X) < 0.6 ? 0 : 1).Cross(normal).Normalized();
        var v = normal.Cross(u);
        // Rows: shift, elevation, residual, 1, u, v. The last three belong to the plane and are eliminated in turn.
        var m = new double[6, 6];
        Span<double> row = stackalloc double[6];
        for (int i = 0; i < points.Length; i++)
        {
            var d = points[i] - center;
            row[0] = (Place(patch[i], beam with { Shift = beam.Shift + step }) - points[i]).Dot(normal) / step;
            row[1] = (Place(patch[i], beam with { Elevation = beam.Elevation + step }) - points[i]).Dot(normal) / step;
            (row[2], row[3], row[4], row[5]) = (d.Dot(normal), 1, d.Dot(u), d.Dot(v));
            for (int r = 0; r < 6; r++)
                for (int c = 0; c < 6; c++) m[r, c] += weights[i] * row[r] * row[c];
        }
        double total = m[3, 3];
        for (int k = 5; k >= 3; k--)
        {
            if (m[k, k] < 1e-12) return new double[7];
            for (int r = 0; r < k; r++)
                for (int c = 0; c < k; c++) m[r, c] -= m[r, k] * m[k, c] / m[k, k];
        }
        return [m[0, 0], m[0, 1], m[1, 1], m[0, 2], m[1, 2], m[2, 2], total];
    }

    /// <summary>Distance between the two sightings; nine pieces of ten are better.</summary>
    private double Gap(BeamCorrection beam)
    {
        var gaps = _patches.AsParallel().Select(p =>
        {
            var points = p.Select(s => Place(s, beam)).ToArray();
            if (Plane(points, Enumerable.Repeat(1.0, points.Length).ToArray()) is not { } f) return 0;
            double Side(bool front)
            {
                var d = Enumerable.Range(0, p.Length).Where(i => p[i].Front == front).Select(i => (points[i] - f.Center).Dot(f.Normal)).Order().ToArray();
                return d[d.Length / 2];
            }
            return Math.Abs(Side(true) - Side(false));
        }).Order().ToArray();
        return gaps[gaps.Length * 9 / 10];
    }
}

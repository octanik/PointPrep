using PointPrep.Core.Geometry;
using PointPrep.Core.Registration;

namespace PointPrep.Scanner;

/// <summary>What the factory calibration leaves out of the points the lidar reports.</summary>
/// <param name="Shift">Place of the beams along the spin axis of the lidar, metres.</param>
/// <param name="Elevation">Added to the angle of all beams above the scan plane, radians.</param>
/// <param name="TurnCos">Error of the angle of the head that repeats once per turn, radians: this times the cosine of the angle ...</param>
/// <param name="TurnSin">... and this times its sine.</param>
public readonly record struct LidarCorrection(double Shift, double Elevation, double TurnCos = 0, double TurnSin = 0)
{
    /// <summary>The true angle of the head, radians.</summary>
    public double Head(double angle) => angle + TurnCos * Math.Cos(angle) + TurnSin * Math.Sin(angle);

    internal LidarCorrection Plus(int which, double change) => which switch
    {
        0 => this with { Shift = Shift + change }, 1 => this with { Elevation = Elevation + change },
        2 => this with { TurnCos = TurnCos + change }, _ => this with { TurnSin = TurnSin + change },
    };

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
public sealed record LidarRefinement(LidarCorrection Correction, int Patches, double Before, double After);

/// <summary>
/// Finds the correction from the scan itself. The head makes a full turn, so the lidar sees every surface twice: with the front
/// and with the back of its sweep. An error of the calibration moves the two in opposite directions, and a wall becomes two
/// walls. The correction is the one that brings them together, on hundreds of flat pieces in all directions. An error of the
/// angle that is the same in both sightings cannot be seen this way.
/// </summary>
public sealed class LidarRefiner(RigidTransform lidar)
{
    private const double Cell = 0.16, Near = 0.3, Far = 5, MaxRoughness = 0.011, Scale = 0.005;
    private const int MaxSamples = 1_500_000, MinPoints = 80, MaxPoints = 400, MinSide = 20, MinPatches = 40, Rounds = 12;

    private readonly record struct Sample(Vec3 Point, double Angle)
    {
        /// <summary>Which half of the sweep; the head turns about the Y axis of the lidar.</summary>
        public bool Front => Point.X > 0;
    }

    private readonly List<Sample[]> _patches = [];

    /// <summary>Picks the flat pieces that were seen with both halves of the sweep.</summary>
    public void Add(RawStation station)
    {
        var samples = station.Samples(MaxSamples).Where(s => s.Point.Length is > Near and < Far)
            .Select(s => new Sample(s.Point, s.Angle)).ToArray();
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
        // The turn needs surfaces that are seen at an angle; without them the two others are still found.
        if (_patches.Count < MinPatches || (Solve(4) ?? Solve(2)) is not { } found) return null;
        double before = Gap(default), after = Gap(found);
        return after < before ? new(found, _patches.Count, before, after) : new(default, _patches.Count, before, before);
    }

    private LidarCorrection? Solve(int unknowns)
    {
        var now = default(LidarCorrection);
        for (int round = 0; round < Rounds; round++)
        {
            // Every piece has a plane of its own, which is eliminated; only the unknowns of the correction are left.
            var m = new double[unknowns + 1, unknowns + 1];
            double weight = 0;
            foreach (var (part, w) in _patches.AsParallel().AsOrdered().Select(p => Equations(p, now, unknowns)).ToArray())
            {
                weight += w;
                for (int r = 0; r <= unknowns; r++)
                    for (int c = 0; c <= unknowns; c++) m[r, c] += part[r, c];
            }
            if (weight <= 0 || Inverse(m, unknowns) is not { } inverse) return null;
            for (int r = 0; r < unknowns; r++)
                now = now.Plus(r, -Enumerable.Range(0, unknowns).Sum(c => inverse[r, c] * m[c, unknowns]));
            // The points of a piece share their errors, so the pieces are counted and not the points.
            double share = m[unknowns, unknowns] / weight * MaxPoints;
            if (round == Rounds - 1 && Enumerable.Range(0, unknowns).Any(k => Math.Sqrt(share * inverse[k, k]) > (k < 2 ? 0.002 : 0.0005))) return null;
        }
        // Far more than an inaccurate calibration: something else is wrong.
        return Math.Abs(now.Shift) > 0.04 || Math.Abs(now.Elevation) > 0.02 || Math.Abs(now.TurnCos) > 0.01 || Math.Abs(now.TurnSin) > 0.01 ? null : now;
    }

    private Vec3 Place(Sample s, LidarCorrection correction) => Turn(correction.Head(s.Angle), lidar.Apply(correction.Apply(s.Point)));

    private static Vec3 Turn(double angle, Vec3 p)
    {
        var (sin, cos) = Math.SinCos(angle);
        return new(cos * p.X + sin * p.Z, p.Y, cos * p.Z - sin * p.X);
    }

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

    /// <summary>Normal equations of one piece: the unknowns and the residual in the last row and column, and the sum of the weights.</summary>
    private (double[,] M, double Weight) Equations(Sample[] patch, LidarCorrection now, int unknowns)
    {
        const double step = 1e-4;
        int size = unknowns + 4, residual = unknowns;
        var nothing = (new double[unknowns + 1, unknowns + 1], 0.0);
        var points = patch.Select(s => Place(s, now)).ToArray();
        var weights = Enumerable.Repeat(1.0, points.Length).ToArray();
        (Vec3 Center, Vec3 Normal, double, double)? plane = null;
        for (int k = 0; k < 3; k++)
        {
            if ((plane = Plane(points, weights)) is not { } f) return nothing;
            for (int i = 0; i < points.Length; i++)
            {
                double r = (points[i] - f.Center).Dot(f.Normal) / Scale;
                weights[i] = 1 / (1 + r * r);
            }
        }
        var (center, normal, _, _) = plane!.Value;
        var u = Vec3.Unit(Math.Abs(normal.X) < 0.6 ? 0 : 1).Cross(normal).Normalized();
        var v = normal.Cross(u);
        var moved = Enumerable.Range(0, unknowns).Select(k => now.Plus(k, step)).ToArray();
        // Columns: the unknowns, the residual, 1, u, v. The last three belong to the plane and are eliminated in turn.
        var m = new double[size, size];
        Span<double> row = stackalloc double[size];
        for (int i = 0; i < points.Length; i++)
        {
            var d = points[i] - center;
            for (int k = 0; k < unknowns; k++) row[k] = (Place(patch[i], moved[k]) - points[i]).Dot(normal) / step;
            (row[residual], row[residual + 1], row[residual + 2], row[residual + 3]) = (d.Dot(normal), 1, d.Dot(u), d.Dot(v));
            for (int r = 0; r < size; r++)
                for (int c = 0; c < size; c++) m[r, c] += weights[i] * row[r] * row[c];
        }
        double total = m[residual + 1, residual + 1];
        for (int k = size - 1; k > residual; k--)
        {
            if (m[k, k] < 1e-12) return nothing;
            for (int r = 0; r < k; r++)
                for (int c = 0; c < k; c++) m[r, c] -= m[r, k] * m[k, c] / m[k, k];
        }
        return (m, total);
    }

    /// <summary>Gauss–Jordan; null when the matrix is singular.</summary>
    private static double[,]? Inverse(double[,] a, int n)
    {
        var m = new double[n, 2 * n];
        for (int r = 0; r < n; r++)
        {
            for (int c = 0; c < n; c++) m[r, c] = a[r, c];
            m[r, n + r] = 1;
        }
        for (int k = 0; k < n; k++)
        {
            // Positive definite: no need to change rows.
            if (m[k, k] < 1e-6 * a[k, k] || a[k, k] <= 0) return null;
            double pivot = m[k, k];
            for (int c = 0; c < 2 * n; c++) m[k, c] /= pivot;
            for (int r = 0; r < n; r++)
            {
                if (r == k) continue;
                double f = m[r, k];
                for (int c = 0; c < 2 * n; c++) m[r, c] -= f * m[k, c];
            }
        }
        var inverse = new double[n, n];
        for (int r = 0; r < n; r++)
            for (int c = 0; c < n; c++) inverse[r, c] = m[r, n + c];
        return inverse;
    }

    /// <summary>Distance between the two sightings; nine pieces of ten are better.</summary>
    private double Gap(LidarCorrection correction)
    {
        var gaps = _patches.AsParallel().Select(p =>
        {
            var points = p.Select(s => Place(s, correction)).ToArray();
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

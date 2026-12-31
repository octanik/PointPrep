using PointPrep.Core.Geometry;

namespace PointPrep.Core.Registration;

/// <param name="Overlap">Share of the moving points that meet a flat surface of the target within 50 mm.</param>
/// <param name="MedianError">Median distance to that surface in metres.</param>
public readonly record struct AlignmentQuality(double Overlap, double MedianError);

public sealed record AlignmentResult(RigidTransform Transform, AlignmentQuality Before, AlignmentQuality After, bool Improved);

/// <summary>
/// Point-to-plane ICP that refines the coarse station transform stored by the scanner. The search distance shrinks from
/// 150 mm to 20 mm, and robust weights keep moved objects from pulling the result.
/// </summary>
public sealed class StationAligner
{
    private const int MaxSamples = 60_000;
    private const double MaxShift = 0.5, MaxTurnDegrees = 10, MinOverlap = 0.1;
    private static readonly (double Distance, int Iterations)[] Stages = [(0.15, 20), (0.08, 20), (0.04, 25), (0.02, 25)];

    private readonly PointCloud _target;
    private readonly KdTree _tree;
    private readonly Vec3[] _normals;

    public StationAligner(PointCloud target)
    {
        _target = target;
        _tree = new KdTree(target.Xyz);
        _normals = SurfaceNormals.Estimate(target, _tree);
    }

    public AlignmentResult Align(PointCloud moving, RigidTransform initial)
    {
        int step = Math.Max(1, moving.Count / MaxSamples);
        var samples = Enumerable.Range(0, moving.Count / step).Select(i => moving[i * step]).ToArray();
        var before = Measure(samples, initial);
        var t = initial;
        foreach (var (distance, iterations) in Stages)
            for (int i = 0; i < iterations; i++)
            {
                if (Step(samples, t, distance) is not { } d) break;
                t = d * t;
                if (d.T.Length < 1e-6 && d.AngleDegrees < 1e-5) break;
            }
        var after = Measure(samples, t);
        // The rotation acts about the origin of the moving station, so compare there.
        var change = initial.Inverse() * t;
        bool improved = after.Overlap >= Math.Max(MinOverlap, 0.9 * before.Overlap) && after.MedianError < before.MedianError
                        && change.T.Length < MaxShift && change.AngleDegrees < MaxTurnDegrees;
        return improved ? new(t, before, after, true) : new(initial, before, before, false);
    }

    private AlignmentQuality Measure(Vec3[] samples, RigidTransform t)
    {
        var errors = samples.AsParallel().Select(s =>
        {
            var p = t.Apply(s);
            int i = _tree.Nearest(p, 0.05, out _);
            return i < 0 || _normals[i] == Vec3.Zero ? double.NaN : Math.Abs((p - _target[i]).Dot(_normals[i]));
        }).Where(double.IsFinite).ToArray();
        Array.Sort(errors);
        return errors.Length == 0 ? new(0, double.PositiveInfinity) : new((double)errors.Length / samples.Length, errors[errors.Length / 2]);
    }

    private RigidTransform? Step(Vec3[] samples, RigidTransform t, double maxDistance)
    {
        var sum = new double[6, 7];
        int used = 0;
        double soft = 0.15 * maxDistance;
        Parallel.For(0, samples.Length, () => (M: new double[6, 7], N: 0), (k, _, local) =>
        {
            var p = t.Apply(samples[k]);
            int i = _tree.Nearest(p, maxDistance, out double _);
            if (i < 0 || _normals[i] == Vec3.Zero) return local;
            var n = _normals[i];
            double e = (p - _target[i]).Dot(n), w = 1 / (1 + e / soft * (e / soft));
            var c = p.Cross(n);
            Span<double> row = [c.X, c.Y, c.Z, n.X, n.Y, n.Z, -e];
            for (int a = 0; a < 6; a++)
                for (int b = 0; b < 7; b++) local.M[a, b] += w * row[a] * row[b];
            return (local.M, local.N + 1);
        }, local =>
        {
            lock (sum)
            {
                used += local.N;
                for (int a = 0; a < 6; a++)
                    for (int b = 0; b < 7; b++) sum[a, b] += local.M[a, b];
            }
        });
        if (used < 100 || Solve(sum) is not { } x) return null;
        return RigidTransform.FromRotationVector(new(x[0], x[1], x[2]), new(x[3], x[4], x[5]));
    }

    /// <summary>Gaussian elimination with pivoting; null when the surfaces do not fix all six degrees of freedom.</summary>
    private static double[]? Solve(double[,] m)
    {
        double scale = Enumerable.Range(0, 6).Max(i => m[i, i]);
        for (int c = 0; c < 6; c++)
        {
            int pivot = c;
            for (int r = c + 1; r < 6; r++) if (Math.Abs(m[r, c]) > Math.Abs(m[pivot, c])) pivot = r;
            if (Math.Abs(m[pivot, c]) < 1e-7 * scale) return null;
            for (int k = c; k < 7; k++) (m[c, k], m[pivot, k]) = (m[pivot, k], m[c, k]);
            for (int r = 0; r < 6; r++)
            {
                if (r == c) continue;
                double f = m[r, c] / m[c, c];
                for (int k = c; k < 7; k++) m[r, k] -= f * m[c, k];
            }
        }
        return Enumerable.Range(0, 6).Select(i => m[i, 6] / m[i, i]).ToArray();
    }
}

using System.Collections.Concurrent;
using PointPrep.Core.Geometry;
using PointPrep.Core.Registration;

namespace PointPrep.Core.Measuring;

public enum MeasureKind
{
    /// <summary>One click: from a surface straight to whatever is opposite, like a laser distance meter held against it.</summary>
    Across,
    /// <summary>Between two clicked surfaces, at right angles to them.</summary>
    Surfaces,
    /// <summary>Between two points.</summary>
    Points,
}

/// <param name="From">Start of the measured line.</param>
/// <param name="To">End of the measured line; the distance between the two is the result.</param>
/// <param name="Angle">Degrees between the two surfaces; NaN when the result does not rest on two surfaces.</param>
public readonly record struct Measurement(MeasureKind Kind, Vec3 From, Vec3 To, double Angle)
{
    /// <summary>The clicked place on the first surface when it is not at the start of the line: the surface is extended from
    /// there to <see cref="From"/>.</summary>
    public Vec3? Extension { get; init; }

    /// <summary>Direction of the two surfaces; zero when there are none.</summary>
    public Vec3 Normal { get; init; }

    public double Distance => (To - From).Length;
    public Vec3 Delta => To - From;
    public bool IsBetweenSurfaces => !double.IsNaN(Angle);

    public Measurement Moved(RigidTransform t) => this with
    {
        From = t.Apply(From), To = t.Apply(To), Normal = t.Rotate(Normal), Extension = Extension is { } e ? t.Apply(e) : null,
    };
}

public enum MeasureProblem { NotFlat, NothingOpposite, NotParallel }

/// <summary>
/// Distances that rest on surfaces and not on single points: a point of a scan is off by its noise, a plane fitted to the
/// thousand points around it is not.
/// </summary>
public static class Measurer
{
    // The plane is local, as a tape measure is: a sheet metal wall may bulge by some millimetres over its length.
    private const double Patch = 0.15, MinGap = 0.03, MaxGap = 50, Depth = 0.02, MaxAngle = 10, MinAside = 0.01;
    private const int MinHits = 5;

    /// <summary>The flat surface around a point, no larger than what a measurement should rest on.</summary>
    public static SurfacePlane? SurfaceAt(PointCloud cloud, Vec3 seed) => SurfacePlane.FitAt(cloud, seed, maxRadius: Patch);

    public static Measurement Points(Vec3 a, Vec3 b) => new(MeasureKind.Points, a, b, double.NaN);

    /// <summary>
    /// Between two parallel surfaces at right angles to them. They may face each other or lie side by side at different depths,
    /// like a wall and the door of a cabinet on it. The line is drawn at <paramref name="b"/>.
    /// </summary>
    public static (Measurement? Result, MeasureProblem Problem) Surfaces(PointCloud cloud, Vec3 a, Vec3 b)
    {
        if (SurfaceAt(cloud, a) is not { } p || SurfaceAt(cloud, b) is not { } q) return (null, MeasureProblem.NotFlat);
        // Side by side: an error in the direction grows with the way from one to the other, so it is taken from as large a part of
        // the surfaces as is flat. The places themselves stay local.
        // Across the mean of the normals, so that the order of the clicks does not matter.
        double aside = Aside(q.Point - p.Point, (p.Normal + (q.Normal.Dot(p.Normal) < 0 ? -q.Normal : q.Normal)).Normalized());
        if (aside > Patch)
        {
            double reach = Math.Clamp(aside, 0.4, 2);
            if (SurfacePlane.FitAt(cloud, a, maxRadius: reach) is { } wideP) p = p with { Normal = wideP.Normal };
            if (SurfacePlane.FitAt(cloud, b, maxRadius: reach) is { } wideQ) q = q with { Normal = wideQ.Normal };
        }
        return Between(MeasureKind.Surfaces, p, q) is { } m ? (m, default) : (null, MeasureProblem.NotParallel);
    }

    /// <summary>From the surface at <paramref name="seed"/> to the first thing in front of it.</summary>
    /// <param name="viewer">Somewhere on the side the surface was seen from, such as the scanner: this side is the front.</param>
    /// <param name="visible">Points outside are ignored; null = all count.</param>
    public static (Measurement? Result, MeasureProblem Problem) Across(PointCloud cloud, Vec3 seed, Vec3 viewer, Box3? visible = null)
    {
        if (SurfaceAt(cloud, seed) is not { } p) return (null, MeasureProblem.NotFlat);
        var direction = p.Normal.Dot(viewer - p.Point) < 0 ? -p.Normal : p.Normal;
        // A thin beam first: it goes past the edges of things. A sparse surface needs a thicker one.
        foreach (double radius in (double[])[0.012, 0.03])
        {
            if (FirstHit(cloud, p.Point, direction, radius, visible) is not { } hit) continue;
            // On something round or small there is no plane, and the distance to its nearest side is measured.
            var measured = SurfaceAt(cloud, hit) is { } q ? Between(MeasureKind.Across, p, q) : null;
            return (measured ?? new(MeasureKind.Across, p.Point, p.Point + direction * (hit - p.Point).Dot(direction), double.NaN), default);
        }
        return (null, MeasureProblem.NothingOpposite);
    }

    /// <summary>Null when the surfaces are not parallel enough for a distance to have a meaning.</summary>
    private static Measurement? Between(MeasureKind kind, SurfacePlane p, SurfacePlane q)
    {
        var other = q.Normal.Dot(p.Normal) < 0 ? -q.Normal : q.Normal;
        double angle = Math.Atan2(p.Normal.Cross(other).Length, p.Normal.Dot(other)) * 180 / Math.PI;
        if (angle > MaxAngle) return null;
        // Along the mean of the normals: it does not matter which one was clicked first, and when the surfaces are not quite
        // parallel, the result is the mean of the distances at the two places.
        var n = (p.Normal + other).Normalized();
        var step = n * (q.Point - p.Point).Dot(n);
        // The laser starts from where it was put; between two places the line is at the second one.
        return kind == MeasureKind.Across ? new(kind, p.Point, p.Point + step, angle) { Normal = n }
            : new(kind, q.Point - step, q.Point, angle) { Normal = n, Extension = Aside(q.Point - p.Point, n) > MinAside ? p.Point : null };
    }

    private static double Aside(Vec3 d, Vec3 normal) => (d - normal * d.Dot(normal)).Length;

    /// <summary>The nearest group of points in a beam: a stray point alone does not stop it.</summary>
    private static Vec3? FirstHit(PointCloud cloud, Vec3 from, Vec3 direction, double radius, Box3? visible)
    {
        var hits = new ConcurrentBag<(double Along, int Index)>();
        Parallel.ForEach(Partitioner.Create(0, Math.Max(1, cloud.Count)), range =>
        {
            for (int i = range.Item1; i < Math.Min(range.Item2, cloud.Count); i++)
            {
                var d = cloud[i] - from;
                double along = d.Dot(direction);
                if (along is < MinGap or > MaxGap || d.LengthSquared - along * along > radius * radius) continue;
                if (visible is { } box && !box.Contains(cloud.Xyz[3 * i], cloud.Xyz[3 * i + 1], cloud.Xyz[3 * i + 2])) continue;
                hits.Add((along, i));
            }
        });
        var sorted = hits.Order().ToArray();
        for (int i = 0; i + MinHits <= sorted.Length; i++)
        {
            if (sorted[i + MinHits - 1].Along - sorted[i].Along > Depth) continue;
            int end = i;
            while (end < sorted.Length && sorted[end].Along - sorted[i].Along <= Depth) end++;
            return cloud[sorted[(i + end) / 2].Index];
        }
        return null;
    }
}

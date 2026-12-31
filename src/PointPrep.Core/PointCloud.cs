using PointPrep.Core.Geometry;

namespace PointPrep.Core;

/// <summary>Points in metres. Colours are optional (3 bytes per point), intensity is 0..1.</summary>
public sealed class PointCloud
{
    public PointCloud(float[] xyz, float[] intensity, byte[]? rgb = null)
    {
        if (xyz.Length != 3 * intensity.Length || rgb != null && rgb.Length != xyz.Length)
            throw new ArgumentException("Array lengths do not match.");
        (Xyz, Intensity, Rgb) = (xyz, intensity, rgb);
    }

    public float[] Xyz { get; }
    public float[] Intensity { get; }
    public byte[]? Rgb { get; set; }
    public int Count => Intensity.Length;
    public Vec3 this[int i] => new(Xyz[3 * i], Xyz[3 * i + 1], Xyz[3 * i + 2]);

    public PointCloud Transformed(RigidTransform t)
    {
        var xyz = new float[Xyz.Length];
        Parallel.For(0, Count, i =>
        {
            var p = t.Apply(this[i]);
            (xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]) = ((float)p.X, (float)p.Y, (float)p.Z);
        });
        return new PointCloud(xyz, Intensity, Rgb);
    }

    /// <summary>
    /// The points that are inside <paramref name="box"/> once <paramref name="placement"/> has been applied. The points kept
    /// stay in the coordinates of this cloud.
    /// </summary>
    public PointCloud Cropped(Box3 box, RigidTransform placement)
    {
        var inside = new bool[Count];
        Parallel.For(0, Count, i =>
        {
            var p = placement.Apply(this[i]);
            inside[i] = box.Contains((float)p.X, (float)p.Y, (float)p.Z);
        });
        int n = inside.Count(v => v);
        var (xyz, intensity, rgb) = (new float[3 * n], new float[n], Rgb != null ? new byte[3 * n] : null);
        for (int i = 0, k = 0; i < Count; i++)
        {
            if (!inside[i]) continue;
            Array.Copy(Xyz, 3 * i, xyz, 3 * k, 3);
            if (rgb != null) Array.Copy(Rgb!, 3 * i, rgb, 3 * k, 3);
            intensity[k++] = Intensity[i];
        }
        return new PointCloud(xyz, intensity, rgb);
    }

    public int CountInside(Box3 box)
    {
        int total = 0;
        Parallel.ForEach(System.Collections.Concurrent.Partitioner.Create(0, Math.Max(1, Count)), range =>
        {
            int n = 0;
            for (int i = range.Item1; i < Math.Min(range.Item2, Count); i++)
                if (box.Contains(Xyz[3 * i], Xyz[3 * i + 1], Xyz[3 * i + 2])) n++;
            Interlocked.Add(ref total, n);
        });
        return total;
    }

    /// <summary>Smallest box around the points (an empty cloud gives an empty box at the origin).</summary>
    public Box3 Bounds()
    {
        if (Count == 0) return default;
        Vec3 min = this[0], max = min;
        for (int i = 1; i < Count; i++)
        {
            var p = this[i];
            min = new(Math.Min(min.X, p.X), Math.Min(min.Y, p.Y), Math.Min(min.Z, p.Z));
            max = new(Math.Max(max.X, p.X), Math.Max(max.Y, p.Y), Math.Max(max.Z, p.Z));
        }
        return new(min, max);
    }

    /// <summary>
    /// Box around nearly all points: half a percent is left out at both ends of every axis, so a few stray points far away
    /// do not count. From a sample, so it is quick for large clouds too.
    /// </summary>
    public Box3 TypicalBounds()
    {
        if (Count == 0) return default;
        int step = Math.Max(1, Count / 100_000);
        Vec3 min = Vec3.Zero, max = Vec3.Zero;
        for (int axis = 0; axis < 3; axis++)
        {
            var values = new List<float>(Count / step + 1);
            for (int i = 0; i < Count; i += step) values.Add(Xyz[3 * i + axis]);
            values.Sort();
            int skip = values.Count / 200;
            (min, max) = (min.With(axis, values[skip]), max.With(axis, values[^(skip + 1)]));
        }
        return new(min, max);
    }

    public static PointCloud Merge(IReadOnlyList<PointCloud> clouds)
    {
        int n = clouds.Sum(c => c.Count), at = 0;
        var (xyz, intensity) = (new float[3 * n], new float[n]);
        var rgb = clouds.All(c => c.Rgb != null) ? new byte[3 * n] : null;
        foreach (var c in clouds)
        {
            c.Xyz.CopyTo(xyz, 3 * at);
            c.Intensity.CopyTo(intensity, at);
            if (rgb != null) c.Rgb!.CopyTo(rgb, 3 * at);
            at += c.Count;
        }
        return new PointCloud(xyz, intensity, rgb);
    }
}

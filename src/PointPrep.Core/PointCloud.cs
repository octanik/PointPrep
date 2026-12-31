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

    public static PointCloud Merge(IReadOnlyList<PointCloud> clouds) => new(
        clouds.SelectMany(c => c.Xyz).ToArray(), clouds.SelectMany(c => c.Intensity).ToArray(),
        clouds.All(c => c.Rgb != null) ? clouds.SelectMany(c => c.Rgb!).ToArray() : null);
}

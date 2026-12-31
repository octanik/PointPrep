using PointPrep.Core.Geometry;

namespace PointPrep.Core.Registration;

/// <summary>Surface normals from the nearest neighbours (PCA). Points on edges and in clutter get a zero normal.</summary>
public static class SurfaceNormals
{
    private const int Neighbours = 16;

    public static Vec3[] Estimate(PointCloud cloud, KdTree tree, double maxRoughness = 0.006)
    {
        var normals = new Vec3[cloud.Count];
        Parallel.For(0, cloud.Count, i =>
        {
            Span<int> index = stackalloc int[Neighbours];
            Span<double> distance = stackalloc double[Neighbours];
            int n = tree.Nearest(cloud[i], index, distance);
            if (n < 6) return;
            var mean = Vec3.Zero;
            foreach (int k in index[..n]) mean += cloud[k];
            mean /= n;
            double xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
            foreach (int k in index[..n])
            {
                var d = cloud[k] - mean;
                xx += d.X * d.X; xy += d.X * d.Y; xz += d.X * d.Z; yy += d.Y * d.Y; yz += d.Y * d.Z; zz += d.Z * d.Z;
            }
            var (value, vector) = SmallestEigen(xx / n, xy / n, xz / n, yy / n, yz / n, zz / n);
            if (Math.Sqrt(Math.Max(value, 0)) < maxRoughness) normals[i] = vector;
        });
        return normals;
    }

    /// <summary>Smallest eigenvalue and its vector of a symmetric 3×3 matrix (closed form).</summary>
    public static (double Value, Vec3 Vector) SmallestEigen(double xx, double xy, double xz, double yy, double yz, double zz)
    {
        double q = (xx + yy + zz) / 3, p1 = xy * xy + xz * xz + yz * yz;
        double p = Math.Sqrt(((xx - q) * (xx - q) + (yy - q) * (yy - q) + (zz - q) * (zz - q) + 2 * p1) / 6);
        if (p < 1e-15) return (q, Vec3.Zero);
        double a = (xx - q) / p, b = (yy - q) / p, c = (zz - q) / p, d = xy / p, e = xz / p, f = yz / p;
        double half = (a * (b * c - f * f) - d * (d * c - f * e) + e * (d * f - b * e)) / 2;
        double value = q + 2 * p * Math.Cos(Math.Acos(Math.Clamp(half, -1, 1)) / 3 + 2 * Math.PI / 3);
        Vec3 r0 = new(xx - value, xy, xz), r1 = new(xy, yy - value, yz), r2 = new(xz, yz, zz - value);
        Vec3 u = r0.Cross(r1), v = r0.Cross(r2), w = r1.Cross(r2);
        var best = u.LengthSquared >= v.LengthSquared && u.LengthSquared >= w.LengthSquared ? u
                 : v.LengthSquared >= w.LengthSquared ? v : w;
        return (value, best.LengthSquared > 0 ? best.Normalized() : Vec3.Zero);
    }
}

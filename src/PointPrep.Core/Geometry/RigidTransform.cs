namespace PointPrep.Core.Geometry;

/// <summary>Rotation (rows R0..R2) followed by translation: p' = R·p + T.</summary>
public readonly record struct RigidTransform(Vec3 R0, Vec3 R1, Vec3 R2, Vec3 T)
{
    public static readonly RigidTransform Identity = new(new(1, 0, 0), new(0, 1, 0), new(0, 0, 1), Vec3.Zero);

    public Vec3 Rotate(Vec3 p) => new(R0.Dot(p), R1.Dot(p), R2.Dot(p));
    public Vec3 Apply(Vec3 p) => Rotate(p) + T;

    private Vec3 C0 => new(R0.X, R1.X, R2.X);
    private Vec3 C1 => new(R0.Y, R1.Y, R2.Y);
    private Vec3 C2 => new(R0.Z, R1.Z, R2.Z);

    /// <summary>First <paramref name="b"/>, then <paramref name="a"/>.</summary>
    public static RigidTransform operator *(RigidTransform a, RigidTransform b)
    {
        Vec3 Row(Vec3 r) => new(r.Dot(b.C0), r.Dot(b.C1), r.Dot(b.C2));
        return new(Row(a.R0), Row(a.R1), Row(a.R2), a.Apply(b.T));
    }

    public RigidTransform Inverse()
    {
        var r = new RigidTransform(C0, C1, C2, Vec3.Zero);
        return r with { T = -r.Rotate(T) };
    }

    /// <summary>Rotation angle in degrees.</summary>
    public double AngleDegrees =>
        2 * Math.Atan2(new Vec3(R2.Y - R1.Z, R0.Z - R2.X, R1.X - R0.Y).Length / 2,
                       1 + (R0.X + R1.Y + R2.Z - 1) / 2) * 180 / Math.PI;

    /// <summary>Rotation vector (axis · angle, radians) and translation to a transform (Rodrigues).</summary>
    public static RigidTransform FromRotationVector(Vec3 w, Vec3 t)
    {
        double a = w.Length;
        if (a < 1e-15) return Identity with { T = t };
        var k = w / a;
        double c = Math.Cos(a), s = Math.Sin(a), d = 1 - c;
        return new(new(c + k.X * k.X * d, k.X * k.Y * d - k.Z * s, k.X * k.Z * d + k.Y * s),
                   new(k.Y * k.X * d + k.Z * s, c + k.Y * k.Y * d, k.Y * k.Z * d - k.X * s),
                   new(k.Z * k.X * d - k.Y * s, k.Z * k.Y * d + k.X * s, c + k.Z * k.Z * d), t);
    }

    /// <summary>
    /// From a row-major 4×4 matrix. The rotation is re-orthonormalised (text files carry rounded values);
    /// anything that is not a rotation is rejected.
    /// </summary>
    public static RigidTransform FromMatrix(IReadOnlyList<double> m)
    {
        if (m.Count != 16 || m.Any(v => !double.IsFinite(v))) throw new InvalidDataException("Expected a finite 4x4 matrix.");
        Vec3 a = new(m[0], m[1], m[2]), b = new(m[4], m[5], m[6]), c = new(m[8], m[9], m[10]);
        var x = a.Normalized();
        var y = (b - x * x.Dot(b)).Normalized();
        var z = x.Cross(y);
        if ((x - a).Length > 0.01 || (y - b).Length > 0.01 || (z - c).Length > 0.01)
            throw new InvalidDataException("The matrix is not a rigid transform.");
        return new(x, y, z, new(m[3], m[7], m[11]));
    }

    /// <summary>Unit quaternion (w ≥ 0).</summary>
    public (double W, double X, double Y, double Z) ToQuaternion()
    {
        double m00 = R0.X, m11 = R1.Y, m22 = R2.Z, tr = m00 + m11 + m22;
        double w, x, y, z;
        if (tr > 0)
        {
            double s = Math.Sqrt(tr + 1) * 2;
            (w, x, y, z) = (s / 4, (R2.Y - R1.Z) / s, (R0.Z - R2.X) / s, (R1.X - R0.Y) / s);
        }
        else if (m00 > m11 && m00 > m22)
        {
            double s = Math.Sqrt(1 + m00 - m11 - m22) * 2;
            (w, x, y, z) = ((R2.Y - R1.Z) / s, s / 4, (R0.Y + R1.X) / s, (R0.Z + R2.X) / s);
        }
        else if (m11 > m22)
        {
            double s = Math.Sqrt(1 + m11 - m00 - m22) * 2;
            (w, x, y, z) = ((R0.Z - R2.X) / s, (R0.Y + R1.X) / s, s / 4, (R1.Z + R2.Y) / s);
        }
        else
        {
            double s = Math.Sqrt(1 + m22 - m00 - m11) * 2;
            (w, x, y, z) = ((R1.X - R0.Y) / s, (R0.Z + R2.X) / s, (R1.Z + R2.Y) / s, s / 4);
        }
        double n = Math.Sqrt(w * w + x * x + y * y + z * z) * (w < 0 ? -1 : 1);
        return (w / n, x / n, y / n, z / n);
    }
}

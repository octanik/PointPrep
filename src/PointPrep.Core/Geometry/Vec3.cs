namespace PointPrep.Core.Geometry;

/// <summary>Double precision 3D vector.</summary>
public readonly record struct Vec3(double X, double Y, double Z)
{
    public static readonly Vec3 Zero = new(0, 0, 0);

    public static Vec3 operator +(Vec3 a, Vec3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Vec3 operator -(Vec3 a, Vec3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Vec3 operator -(Vec3 a) => new(-a.X, -a.Y, -a.Z);
    public static Vec3 operator *(Vec3 a, double s) => new(a.X * s, a.Y * s, a.Z * s);
    public static Vec3 operator /(Vec3 a, double s) => new(a.X / s, a.Y / s, a.Z / s);

    /// <summary>Coordinate by axis: 0 = X, 1 = Y, 2 = Z.</summary>
    public double this[int axis] => axis switch { 0 => X, 1 => Y, _ => Z };
    public Vec3 With(int axis, double v) => axis switch { 0 => this with { X = v }, 1 => this with { Y = v }, _ => this with { Z = v } };
    public static Vec3 Unit(int axis) => Zero.With(axis, 1);

    public double Dot(Vec3 b) => X * b.X + Y * b.Y + Z * b.Z;
    public Vec3 Cross(Vec3 b) => new(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X);
    public double LengthSquared => X * X + Y * Y + Z * Z;
    public double Length => Math.Sqrt(LengthSquared);
    public Vec3 Normalized() => Length is > 0 and var l ? this / l : this;
}

namespace PointPrep.Core.Geometry;

/// <summary>Axis-aligned box, Min ≤ Max on every axis.</summary>
public readonly record struct Box3(Vec3 Min, Vec3 Max)
{
    /// <summary>The 12 edges as corner indices, 4 along X, then 4 along Y, then 4 along Z.</summary>
    public static readonly (int A, int B)[] Edges =
    [
        (0, 1), (2, 3), (4, 5), (6, 7),
        (0, 2), (1, 3), (4, 6), (5, 7),
        (0, 4), (1, 5), (2, 6), (3, 7),
    ];

    public static Box3 FromCorners(Vec3 a, Vec3 b) => new(
        new(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Min(a.Z, b.Z)),
        new(Math.Max(a.X, b.X), Math.Max(a.Y, b.Y), Math.Max(a.Z, b.Z)));

    public Vec3 Size => Max - Min;
    public Vec3 Center => (Min + Max) / 2;

    /// <summary>Corner 0..7: bit 0 = max X, bit 1 = max Y, bit 2 = max Z.</summary>
    public Vec3 Corner(int i) => new((i & 1) != 0 ? Max.X : Min.X, (i & 2) != 0 ? Max.Y : Min.Y, (i & 4) != 0 ? Max.Z : Min.Z);

    /// <summary>Replaces the range of one axis; the two values may come in any order.</summary>
    public Box3 WithAxisRange(int axis, double a, double b) =>
        new(Min.With(axis, Math.Min(a, b)), Max.With(axis, Math.Max(a, b)));

    public Box3 Moved(Vec3 d) => new(Min + d, Max + d);
    public Box3 Expanded(double margin) => new(Min - new Vec3(margin, margin, margin), Max + new Vec3(margin, margin, margin));

    /// <summary>
    /// The box that follows the points when they are moved: the centre goes along, and every side keeps its length on the axis
    /// that its direction is nearest to after the rotation. Exact for quarter turns.
    /// </summary>
    public Box3 Following(RigidTransform t)
    {
        var (size, half) = (Size, Vec3.Zero);
        Vec3[] rows = [t.R0, t.R1, t.R2];
        var free = new List<int> { 0, 1, 2 };
        foreach (int axis in Enumerable.Range(0, 3).OrderByDescending(a => Enumerable.Range(0, 3).Max(b => Math.Abs(rows[a][b]))))
        {
            int from = free.MaxBy(b => Math.Abs(rows[axis][b]));
            free.Remove(from);
            half = half.With(axis, size[from] / 2);
        }
        var c = t.Apply(Center);
        return new(c - half, c + half);
    }

    /// <summary>Compared in single precision, exactly as the viewer's shader does: what is seen is what is exported.</summary>
    public bool Contains(float x, float y, float z) =>
        x >= (float)Min.X && y >= (float)Min.Y && z >= (float)Min.Z && x <= (float)Max.X && y <= (float)Max.Y && z <= (float)Max.Z;
}

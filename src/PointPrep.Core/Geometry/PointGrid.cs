namespace PointPrep.Core.Geometry;

/// <summary>Points sorted into cubes: a quick way to get the points of a small box from a cloud of millions.</summary>
public sealed class PointGrid
{
    private const int Offset = 1 << 20;

    private readonly double _cell;
    private readonly int[] _order;
    private readonly Dictionary<long, (int From, int To)> _cells = [];

    public PointGrid(float[] xyz, double cell)
    {
        _cell = cell;
        _order = Enumerable.Range(0, xyz.Length / 3).ToArray();
        var keys = new long[_order.Length];
        Parallel.For(0, keys.Length, i => keys[i] = Key(xyz, i, cell));
        Array.Sort(keys, _order);
        for (int from = 0, to; from < keys.Length; from = to)
        {
            for (to = from + 1; to < keys.Length && keys[to] == keys[from]; to++) { }
            _cells[keys[from]] = (from, to);
        }
    }

    /// <summary>Adds the points of all cubes that touch the box.</summary>
    public void Collect(Vec3 min, Vec3 max, List<int> found)
    {
        for (int x = Index(min.X, _cell); x <= Index(max.X, _cell); x++)
            for (int y = Index(min.Y, _cell); y <= Index(max.Y, _cell); y++)
                for (int z = Index(min.Z, _cell); z <= Index(max.Z, _cell); z++)
                    if (_cells.TryGetValue(Key(x, y, z), out var c)) found.AddRange(_order.AsSpan(c.From, c.To - c.From));
    }

    /// <summary>The same number for all points of a cube with sides of <paramref name="cell"/>.</summary>
    public static long Key(float[] xyz, int i, double cell) => Key(Index(xyz[3 * i], cell), Index(xyz[3 * i + 1], cell), Index(xyz[3 * i + 2], cell));

    private static long Key(int x, int y, int z) => (long)(x + Offset) << 42 | (long)(y + Offset) << 21 | (uint)(z + Offset);

    /// <summary>Far away points share the outermost cubes.</summary>
    private static int Index(double v, double cell) => (int)Math.Clamp(Math.Floor(v / cell), -Offset, Offset - 1);
}

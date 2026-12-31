namespace PointPrep.Core.Geometry;

/// <summary>Static KD-tree over packed xyz floats. Queries are allocation free and thread safe.</summary>
public sealed class KdTree
{
    private const int LeafSize = 12;
    private readonly float[] _p;
    private readonly int[] _idx;
    private readonly List<Node> _nodes = [];

    private readonly record struct Node(int Start, int End, int Left, int Right, int Axis, float Split);

    public KdTree(float[] xyz)
    {
        _p = xyz;
        _idx = Enumerable.Range(0, xyz.Length / 3).ToArray();
        if (_idx.Length > 0) Build(0, _idx.Length);
    }

    private int Build(int start, int end)
    {
        int id = _nodes.Count;
        _nodes.Add(new(start, end, -1, -1, 0, 0));
        if (end - start <= LeafSize) return id;
        Span<float> lo = [float.MaxValue, float.MaxValue, float.MaxValue], hi = [float.MinValue, float.MinValue, float.MinValue];
        for (int k = start; k < end; k++)
            for (int a = 0; a < 3; a++)
            {
                float v = _p[3 * _idx[k] + a];
                if (v < lo[a]) lo[a] = v;
                if (v > hi[a]) hi[a] = v;
            }
        int axis = 0;
        for (int a = 1; a < 3; a++) if (hi[a] - lo[a] > hi[axis] - lo[axis]) axis = a;
        int mid = (start + end) / 2;
        Select(start, end - 1, mid, axis);
        float split = _p[3 * _idx[mid] + axis];
        int left = Build(start, mid), right = Build(mid, end);
        _nodes[id] = new(start, end, left, right, axis, split);
        return id;
    }

    private void Select(int lo, int hi, int k, int axis)
    {
        while (hi > lo)
        {
            float pivot = _p[3 * _idx[(lo + hi) >>> 1] + axis];
            int i = lo, j = hi;
            while (i <= j)
            {
                while (_p[3 * _idx[i] + axis] < pivot) i++;
                while (_p[3 * _idx[j] + axis] > pivot) j--;
                if (i <= j) { (_idx[i], _idx[j]) = (_idx[j], _idx[i]); i++; j--; }
            }
            if (k <= j) hi = j;
            else if (k >= i) lo = i;
            else return;
        }
    }

    /// <summary>Nearest point within <paramref name="maxDistance"/>, or -1.</summary>
    public int Nearest(Vec3 q, double maxDistance, out double distance)
    {
        Span<int> i = stackalloc int[1];
        Span<double> d = stackalloc double[1];
        int n = Nearest(q, i, d, maxDistance);
        distance = n > 0 ? d[0] : double.PositiveInfinity;
        return n > 0 ? i[0] : -1;
    }

    /// <summary>Fills the spans with the nearest points in order of distance; returns how many were found.</summary>
    public int Nearest(Vec3 q, Span<int> index, Span<double> distance, double maxDistance = double.PositiveInfinity)
    {
        int found = 0;
        double worst = maxDistance * maxDistance;
        if (_nodes.Count > 0) Search(0, q, index, distance, ref found, ref worst);
        for (int k = 0; k < found; k++) distance[k] = Math.Sqrt(distance[k]);
        return found;
    }

    private void Search(int id, Vec3 q, Span<int> index, Span<double> d2, ref int found, ref double worst)
    {
        var n = _nodes[id];
        if (n.Left < 0)
        {
            for (int k = n.Start; k < n.End; k++)
            {
                int i = _idx[k];
                double dx = _p[3 * i] - q.X, dy = _p[3 * i + 1] - q.Y, dz = _p[3 * i + 2] - q.Z, d = dx * dx + dy * dy + dz * dz;
                if (d > worst || found == index.Length && d >= worst) continue;
                int at = found < index.Length ? found++ : found - 1;
                for (; at > 0 && d2[at - 1] > d; at--) (d2[at], index[at]) = (d2[at - 1], index[at - 1]);
                (d2[at], index[at]) = (d, i);
                if (found == index.Length) worst = d2[found - 1];
            }
            return;
        }
        double side = (n.Axis == 0 ? q.X : n.Axis == 1 ? q.Y : q.Z) - n.Split;
        Search(side < 0 ? n.Left : n.Right, q, index, d2, ref found, ref worst);
        if (side * side <= worst) Search(side < 0 ? n.Right : n.Left, q, index, d2, ref found, ref worst);
    }
}

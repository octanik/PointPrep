using System.Globalization;
using System.Text;

namespace PointPrep.Core.IO;

/// <summary>
/// Reads PCD files with <c>DATA binary</c>. The layout comes from the header, so extra fields are skipped.
/// Coordinates are returned as stored; intensity 0..255 becomes 0..1. Points that are not finite are dropped.
/// </summary>
public static class PcdReader
{
    public static PointCloud Read(string path)
    {
        var data = File.ReadAllBytes(path);
        var header = new Dictionary<string, string[]>(StringComparer.OrdinalIgnoreCase);
        int pos = 0;
        while (!header.ContainsKey("DATA"))
        {
            int end = Array.IndexOf(data, (byte)'\n', pos, Math.Min(data.Length - pos, 4096));
            if (end < 0) throw Bad(path, "the PCD header is incomplete");
            var words = Encoding.ASCII.GetString(data, pos, end - pos).Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
            if (words.Length > 0 && !words[0].StartsWith('#')) header[words[0]] = words[1..];
            pos = end + 1;
        }

        string[] Get(string key) => header.TryGetValue(key, out var v) && v.Length > 0 ? v : throw Bad(path, $"{key} is missing");
        int Int(string s) => int.TryParse(s, NumberStyles.None, CultureInfo.InvariantCulture, out var v) ? v : throw Bad(path, $"bad number '{s}'");

        if (!Get("DATA")[0].Equals("binary", StringComparison.OrdinalIgnoreCase))
            throw Bad(path, $"DATA {Get("DATA")[0]} is not supported (only binary)");
        string[] fields = Get("FIELDS"), sizes = Get("SIZE"), types = Get("TYPE");
        var counts = header.TryGetValue("COUNT", out var c) ? c : fields.Select(_ => "1").ToArray();
        if (sizes.Length != fields.Length || types.Length != fields.Length || counts.Length != fields.Length)
            throw Bad(path, "FIELDS, SIZE, TYPE and COUNT differ in length");

        int stride = 0;
        var offsets = new Dictionary<string, int>();
        for (int f = 0; f < fields.Length; f++)
        {
            if (types[f] == "F" && sizes[f] == "4") offsets[fields[f].ToLowerInvariant()] = stride;
            stride = checked(stride + Int(sizes[f]) * Int(counts[f]));
        }
        if (!offsets.TryGetValue("x", out int ox) || !offsets.TryGetValue("y", out int oy) || !offsets.TryGetValue("z", out int oz))
            throw Bad(path, "x, y and z must be 4 byte floats");
        int oi = offsets.GetValueOrDefault("intensity", -1);
        int n = Int(Get("POINTS")[0]);
        if ((long)n * stride > data.Length - pos) throw Bad(path, $"the file ends before point {n}");

        var xyz = new List<float>(3 * n);
        var intensity = new List<float>(n);
        for (int i = 0; i < n; i++)
        {
            int at = pos + i * stride;
            float x = BitConverter.ToSingle(data, at + ox), y = BitConverter.ToSingle(data, at + oy), z = BitConverter.ToSingle(data, at + oz);
            if (!float.IsFinite(x + y + z)) continue;
            xyz.Add(x); xyz.Add(y); xyz.Add(z);
            float v = oi < 0 ? 0 : BitConverter.ToSingle(data, at + oi) / 255f;
            intensity.Add(float.IsFinite(v) ? Math.Clamp(v, 0, 1) : 0);
        }
        return new PointCloud([.. xyz], [.. intensity]);
    }

    private static InvalidDataException Bad(string path, string why) => new($"{Path.GetFileName(path)}: {why}.");
}

using System.Text;
using PointPrep.Core.Geometry;
using PointPrep.Core.IO;

namespace PointPrep.Tests;

/// <summary>Writes the parts of a ROS bag that the reader needs.</summary>
internal sealed class BagFile
{
    private readonly MemoryStream _chunk = new();
    private readonly Dictionary<string, int> _connections = [];

    public bool Lz4 { get; init; }

    public void Add(string topic, string type, double time, byte[] message)
    {
        if (!_connections.TryGetValue(topic, out int id))
        {
            _connections[topic] = id = _connections.Count;
            Record(_chunk, [("op", [7]), ("conn", BitConverter.GetBytes(id)), ("topic", Text(topic))], Header([("type", Text(type))]));
        }
        Record(_chunk, [("op", [2]), ("conn", BitConverter.GetBytes(id)), ("time", Stamp(time))], message);
    }

    public byte[] ToArray(bool finished = true)
    {
        var file = new MemoryStream();
        file.Write("#ROSBAG V2.0\n"u8);
        byte[] raw = _chunk.ToArray(), data = Lz4 ? Frame(raw) : raw;
        // The index comes after the chunks; its place is filled in last.
        long start = file.Position;
        void FileHeader(long index) => Record(file, [("op", [3]), ("index_pos", BitConverter.GetBytes(index))], new byte[64]);
        FileHeader(0);
        Record(file, [("op", [5]), ("compression", Text(Lz4 ? "lz4" : "none")), ("size", BitConverter.GetBytes(raw.Length))], data);
        long index = file.Position;
        Record(file, [("op", [6])], new byte[12]);
        file.Position = start;
        FileHeader(finished ? index : 0);
        return file.ToArray();
    }

    /// <summary>A frame whose blocks hold only literals, except for repeated bytes.</summary>
    public static byte[] Frame(byte[] data, bool stored = false)
    {
        var o = new MemoryStream();
        o.Write([0x04, 0x22, 0x4D, 0x18]);
        byte[] descriptor = [0b0100_0100, 0x70]; // linked blocks, content checksum
        o.Write(descriptor);
        o.WriteByte((byte)(Core.IO.Lz4.Checksum(descriptor) >> 8));
        for (int at = 0; at < data.Length;)
        {
            int n = Math.Min(data.Length - at, 1 << 20);
            byte[] block = stored ? data[at..(at + n)] : [.. Length(0xF0, n), .. data.AsSpan(at, n)];
            o.Write(BitConverter.GetBytes((uint)block.Length | (stored ? 0x80000000 : 0)));
            o.Write(block);
            at += n;
        }
        o.Write(new byte[4]);
        o.Write(BitConverter.GetBytes(Core.IO.Lz4.Checksum(data)));
        return o.ToArray();

        static IEnumerable<byte> Length(byte token, int n)
        {
            if (n < 15) return [(byte)(n << 4)];
            return [token, .. Enumerable.Repeat((byte)255, (n - 15) / 255), (byte)((n - 15) % 255)];
        }
    }

    // ---------------- Messages of the scanner ----------------

    public void AddAngle(double time, double degrees)
    {
        var m = new BinaryWriter(new MemoryStream());
        MessageHeader(m, time, "");
        for (int k = 0; k < 37; k++) m.Write(k == 25 ? degrees : 0.0);
        // The recording time is late and uneven, as in real files.
        Add("/motor/angle", "sensor_msgs/Imu", time + 0.05 + 0.04 * Math.Sin(1000 * time), ((MemoryStream)m.BaseStream).ToArray());
    }

    /// <param name="points">Columns one after another, each with a value for all rings; NaN = no return.</param>
    public void AddSweep(double time, int rings, IReadOnlyList<(Vec3 Point, float Intensity, double Offset)> points, bool ringsFirst = false)
    {
        var m = new BinaryWriter(new MemoryStream());
        MessageHeader(m, time, "vanjee_lidar");
        m.Write(points.Count / rings);
        m.Write(rings);
        (string, int, byte)[] fields = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 7), ("ring", 16, 4), ("timestamp", 18, 8)];
        m.Write(fields.Length);
        foreach (var (name, offset, type) in fields)
        {
            m.Write(name.Length);
            m.Write(Text(name));
            m.Write(offset);
            m.Write(type);
            m.Write(1);
        }
        m.Write((byte)0);
        m.Write(26);
        m.Write(26 * rings);
        m.Write(26 * points.Count);
        for (int i = 0; i < points.Count; i++)
        {
            var (p, intensity, offset) = points[i];
            m.Write((float)p.X); m.Write((float)p.Y); m.Write((float)p.Z); m.Write(intensity);
            m.Write((ushort)((ringsFirst ? i / (points.Count / rings) : i % rings) + 1));
            m.Write(offset);
        }
        m.Write((byte)0);
        Add("/vanjee_points722h", "sensor_msgs/PointCloud2", time + 0.1, ((MemoryStream)m.BaseStream).ToArray());
    }

    private static void MessageHeader(BinaryWriter m, double time, string frame)
    {
        m.Write(1);
        m.Write(Stamp(time));
        m.Write(frame.Length);
        m.Write(Text(frame));
    }

    private static byte[] Stamp(double time)
    {
        uint seconds = (uint)time;
        return [.. BitConverter.GetBytes(seconds), .. BitConverter.GetBytes((uint)Math.Round((time - seconds) * 1e9))];
    }

    private static byte[] Text(string s) => Encoding.ASCII.GetBytes(s);

    private static byte[] Header((string Name, byte[] Value)[] fields) => [.. fields.SelectMany(f =>
        (byte[])[.. BitConverter.GetBytes(f.Name.Length + 1 + f.Value.Length), .. Text(f.Name), (byte)'=', .. f.Value])];

    private static void Record(Stream s, (string, byte[])[] fields, byte[] data)
    {
        byte[] header = Header(fields);
        s.Write(BitConverter.GetBytes(header.Length));
        s.Write(header);
        s.Write(BitConverter.GetBytes(data.Length));
        s.Write(data);
    }
}

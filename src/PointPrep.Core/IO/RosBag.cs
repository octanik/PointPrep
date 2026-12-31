using System.Buffers.Binary;
using System.Text;

namespace PointPrep.Core.IO;

/// <param name="Time">When the message was recorded, seconds.</param>
public readonly record struct RosMessage(string Topic, string Type, double Time, ReadOnlyMemory<byte> Data);

/// <summary>Reads the messages of a ROS 1 bag (version 2.0) in file order, one chunk in memory at a time.</summary>
public static class RosBag
{
    // Chunks are usually less than a megabyte; the limits only keep a damaged size from taking all the memory.
    private const int MaxHeader = 1 << 20, MaxRecord = 1 << 28;
    private static readonly byte[] Signature = "#ROSBAG V2.0\n"u8.ToArray();

    /// <exception cref="InvalidDataException">The file is damaged, or its recording was never finished.</exception>
    /// <param name="topics">Messages of other topics are skipped; null reads everything.</param>
    public static IEnumerable<RosMessage> Read(string path, IReadOnlySet<string>? topics = null)
    {
        using var file = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 16, FileOptions.SequentialScan);
        var start = new byte[Signature.Length];
        if (file.ReadAtLeast(start, start.Length, false) < start.Length || !start.AsSpan().SequenceEqual(Signature))
            throw Bad(path, "not a ROS bag of version 2.0");

        var connections = new Dictionary<int, (string Topic, string Type)>();
        for (bool first = true; first || file.Position < file.Length; first = false)
        {
            var header = Fields(Part(file, path, MaxHeader), path);
            int op = Op(header, path);
            if (first && op != 3) throw Bad(path, "the header is missing");
            if (op == 3)
            {
                // The recorder fills in the place of the index last of all.
                long index = BinaryPrimitives.ReadInt64LittleEndian(Field(header, "index_pos", 8, path).Span);
                if (index <= 0 || index > file.Length) throw Bad(path, "the recording was not finished or the file is cut off");
            }
            if (op != 5)
            {
                // Outside the chunks there are only indexes and copies of the connections.
                file.Seek(Size(file, path, MaxRecord), SeekOrigin.Current);
                continue;
            }
            byte[] data = Part(file, path, MaxRecord);
            string compression = Text(header, "compression", path);
            byte[] chunk = compression switch
            {
                "none" => data,
                "lz4" => Lz4.DecodeFrame(data, Int(header, "size", path)),
                _ => throw Bad(path, $"compression '{compression}' is not supported"),
            };
            for (int at = 0; at < chunk.Length;)
            {
                var h = Fields(Slice(chunk, ref at, path), path);
                var body = Slice(chunk, ref at, path);
                switch (Op(h, path))
                {
                    case 7:
                        connections[Int(h, "conn", path)] = (Text(h, "topic", path), Text(Fields(body, path), "type", path));
                        break;
                    case 2:
                        if (!connections.TryGetValue(Int(h, "conn", path), out var c)) throw Bad(path, "a message without a connection");
                        if (topics?.Contains(c.Topic) == false) break;
                        var time = Field(h, "time", 8, path).Span;
                        yield return new(c.Topic, c.Type, BinaryPrimitives.ReadUInt32LittleEndian(time)
                                                          + 1e-9 * BinaryPrimitives.ReadUInt32LittleEndian(time[4..]), body);
                        break;
                }
            }
        }
    }

    // ---------------- Records ----------------

    private static int Size(Stream file, string path, int limit)
    {
        Span<byte> size = stackalloc byte[4];
        if (file.ReadAtLeast(size, 4, false) < 4) throw Bad(path, "the file ends early");
        uint n = BinaryPrimitives.ReadUInt32LittleEndian(size);
        if (n > file.Length - file.Position) throw Bad(path, "the file ends early");
        return n <= limit ? (int)n : throw Bad(path, "a record is too large");
    }

    private static byte[] Part(Stream file, string path, int limit)
    {
        var data = new byte[Size(file, path, limit)];
        file.ReadExactly(data);
        return data;
    }

    private static ReadOnlyMemory<byte> Slice(ReadOnlyMemory<byte> data, ref int at, string path)
    {
        if (data.Length - at < 4) throw Bad(path, "a record is cut off");
        uint n = BinaryPrimitives.ReadUInt32LittleEndian(data.Span[at..]);
        at += 4;
        if (n > data.Length - at) throw Bad(path, "a record is cut off");
        at += (int)n;
        return data.Slice(at - (int)n, (int)n);
    }

    /// <summary>name=value pairs, each with its length in front.</summary>
    private static Dictionary<string, ReadOnlyMemory<byte>> Fields(ReadOnlyMemory<byte> data, string path)
    {
        var fields = new Dictionary<string, ReadOnlyMemory<byte>>();
        for (int at = 0; at < data.Length;)
        {
            var field = Slice(data, ref at, path);
            int split = field.Span.IndexOf((byte)'=');
            if (split < 0) throw Bad(path, "a bad header field");
            fields[Encoding.ASCII.GetString(field.Span[..split])] = field[(split + 1)..];
        }
        return fields;
    }

    private static ReadOnlyMemory<byte> Field(Dictionary<string, ReadOnlyMemory<byte>> fields, string name, int size, string path) =>
        fields.TryGetValue(name, out var v) && (size == 0 || v.Length == size) ? v : throw Bad(path, $"the header field '{name}' is missing");

    private static int Op(Dictionary<string, ReadOnlyMemory<byte>> fields, string path) => Field(fields, "op", 1, path).Span[0];
    private static string Text(Dictionary<string, ReadOnlyMemory<byte>> fields, string name, string path) => Encoding.UTF8.GetString(Field(fields, name, 0, path).Span);

    private static int Int(Dictionary<string, ReadOnlyMemory<byte>> fields, string name, string path)
    {
        int v = BinaryPrimitives.ReadInt32LittleEndian(Field(fields, name, 4, path).Span);
        return v is >= 0 and <= MaxRecord ? v : throw Bad(path, $"bad value in the header field '{name}'");
    }

    private static InvalidDataException Bad(string path, string why) => new($"{Path.GetFileName(path)}: {why}.");
}

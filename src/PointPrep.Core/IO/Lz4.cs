using System.Buffers.Binary;

namespace PointPrep.Core.IO;

/// <summary>Decompresses the LZ4 frame format and verifies its checksums.</summary>
public static class Lz4
{
    private const uint Magic = 0x184D2204;

    /// <param name="size">Size of the decompressed data, which the container must know.</param>
    public static byte[] DecodeFrame(ReadOnlySpan<byte> source, int size)
    {
        int at = 0, written = 0;
        if (UInt32(source, ref at) != Magic) throw Bad("not an LZ4 frame");
        int flags = Byte(source, ref at);
        if (flags >> 6 != 1) throw Bad("unknown LZ4 version");
        if ((flags & 1) != 0) throw Bad("LZ4 dictionaries are not supported");
        bool blockChecksum = (flags & 0x10) != 0, contentChecksum = (flags & 4) != 0;
        at += 1 + ((flags & 8) != 0 ? 8 : 0); // block size and content size
        if (at >= source.Length) throw Bad("the data ends early");
        if ((byte)(Checksum(source[4..at]) >> 8) != source[at++]) throw Bad("damaged header");
        var output = new byte[size];
        while (true)
        {
            uint header = UInt32(source, ref at);
            if (header == 0) break;
            int length = (int)(header & 0x7FFFFFFF);
            if (length > source.Length - at) throw Bad("the data ends early");
            var block = source.Slice(at, length);
            if ((header & 0x80000000) == 0) written = DecodeBlock(block, output, written);
            else if (length > size - written) throw Bad("more data than announced");
            else
            {
                block.CopyTo(output.AsSpan(written));
                written += length;
            }
            at += length;
            if (blockChecksum && UInt32(source, ref at) != Checksum(block)) throw Bad("damaged data");
        }
        if (contentChecksum && UInt32(source, ref at) != Checksum(output.AsSpan(0, written))) throw Bad("damaged data");
        return written == size ? output : throw Bad("less data than announced");
    }

    /// <summary>Appends one block; it may refer back to the blocks before it. Returns the new end of the output.</summary>
    private static int DecodeBlock(ReadOnlySpan<byte> source, Span<byte> output, int written)
    {
        for (int at = 0; ;)
        {
            int token = Byte(source, ref at);
            int literals = Length(source, ref at, token >> 4);
            if (literals > source.Length - at || literals > output.Length - written) throw Bad("bad literal length");
            source.Slice(at, literals).CopyTo(output[written..]);
            at += literals;
            written += literals;
            if (at == source.Length) return written; // the last sequence has no match

            int distance = Byte(source, ref at) | Byte(source, ref at) << 8;
            int match = Length(source, ref at, token & 15);
            if (distance == 0 || distance > written || match > output.Length - written - 4) throw Bad("bad match");
            match += 4;
            // An overlapping match repeats itself: copy at most one distance at a time.
            for (int from = written - distance; match > 0;)
            {
                int n = Math.Min(match, written - from);
                output.Slice(from, n).CopyTo(output[written..]);
                written += n;
                match -= n;
            }
        }
    }

    private static int Length(ReadOnlySpan<byte> source, ref int at, int nibble)
    {
        if (nibble < 15) return nibble;
        int length = nibble, b;
        do length += b = Byte(source, ref at); // the condition leaves room for one more
        while (b == 255 && length < int.MaxValue - 255);
        return length;
    }

    /// <summary>xxHash32 with seed 0.</summary>
    public static uint Checksum(ReadOnlySpan<byte> data)
    {
        const uint p1 = 2654435761, p2 = 2246822519, p3 = 3266489917, p4 = 668265263, p5 = 374761393;
        uint total = (uint)data.Length, h;
        if (data.Length >= 16)
        {
            uint a = unchecked(p1 + p2), b = p2, c = 0, d = unchecked(0 - p1);
            for (; data.Length >= 16; data = data[16..])
            {
                a = Round(a, data);
                b = Round(b, data[4..]);
                c = Round(c, data[8..]);
                d = Round(d, data[12..]);
            }
            h = uint.RotateLeft(a, 1) + uint.RotateLeft(b, 7) + uint.RotateLeft(c, 12) + uint.RotateLeft(d, 18);
        }
        else h = p5;
        h += total;
        for (; data.Length >= 4; data = data[4..]) h = uint.RotateLeft(h + BinaryPrimitives.ReadUInt32LittleEndian(data) * p3, 17) * p4;
        foreach (byte v in data) h = uint.RotateLeft(h + v * p5, 11) * p1;
        h = (h ^ h >> 15) * p2;
        h = (h ^ h >> 13) * p3;
        return h ^ h >> 16;

        static uint Round(uint sum, ReadOnlySpan<byte> data) =>
            uint.RotateLeft(sum + BinaryPrimitives.ReadUInt32LittleEndian(data) * p2, 13) * p1;
    }

    private static int Byte(ReadOnlySpan<byte> source, ref int at) => at < source.Length ? source[at++] : throw Bad("the data ends early");

    private static uint UInt32(ReadOnlySpan<byte> source, ref int at)
    {
        if (source.Length - at < 4) throw Bad("the data ends early");
        at += 4;
        return BinaryPrimitives.ReadUInt32LittleEndian(source[(at - 4)..]);
    }

    private static InvalidDataException Bad(string why) => new($"LZ4: {why}.");
}

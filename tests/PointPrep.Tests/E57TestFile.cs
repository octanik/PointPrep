using System.Xml.Linq;
using PointPrep.Core.IO;

namespace PointPrep.Tests;

/// <summary>Small independent E57 reader for the tests: checks every page checksum and unpacks what the writer writes.</summary>
internal sealed class E57TestFile
{
    private readonly byte[] _file;
    public XElement Root { get; }

    public E57TestFile(string path)
    {
        _file = File.ReadAllBytes(path);
        Assert.Equal(0, _file.Length % 1024);
        for (int p = 0; p < _file.Length; p += 1024)
        {
            uint stored = (uint)(_file[p + 1020] << 24 | _file[p + 1021] << 16 | _file[p + 1022] << 8 | _file[p + 1023]);
            Assert.Equal(Crc32C.Compute(_file.AsSpan(p, 1020)), stored);
        }
        Assert.Equal("ASTM-E57", System.Text.Encoding.ASCII.GetString(_file, 0, 8));
        Assert.Equal(_file.Length, BitConverter.ToInt64(_file, 16));
        using var xml = new MemoryStream(Read(BitConverter.ToInt64(_file, 24), BitConverter.ToInt64(_file, 32)));
        Root = XElement.Load(xml);
        foreach (var e in Root.DescendantsAndSelf()) e.Name = e.Name.LocalName;
    }

    public XElement[] Scans => Root.Element("data3D")!.Elements().ToArray();
    public XElement[] Images => Root.Element("images2D")!.Elements().ToArray();

    private byte[] Read(long physical, long count)
    {
        Assert.True(physical % 1024 < 1020);
        var result = new byte[count];
        for (long i = 0; i < count; i++)
        {
            result[i] = _file[physical++];
            if (physical % 1024 == 1020) physical += 4;
        }
        return result;
    }

    public byte[] Blob(XElement e)
    {
        long length = (long)e.Attribute("length")!;
        var section = Read((long)e.Attribute("fileOffset")!, 16 + length);
        Assert.Equal(0, section[0]);
        Assert.True(BitConverter.ToInt64(section, 8) >= 16 + length);
        return section[16..];
    }

    /// <summary>Byte streams of the fields, in the order of the prototype.</summary>
    public byte[][] Points(XElement scan)
    {
        var points = scan.Element("points")!;
        long offset = (long)points.Attribute("fileOffset")!;
        var header = Read(offset, 32);
        Assert.Equal(1, header[0]);
        var section = Read(offset, BitConverter.ToInt64(header, 8));
        Assert.Equal(offset + 32 + ((offset % 1024 + 32) >= 1020 ? 4 : 0), BitConverter.ToInt64(header, 16));
        int fields = points.Element("prototype")!.Elements().Count();
        var streams = Enumerable.Range(0, fields).Select(_ => new List<byte>()).ToArray();
        int at = 32;
        for (; at < section.Length; at += BitConverter.ToUInt16(section, at + 2) + 1)
        {
            Assert.Equal(1, section[at]); // data packets only: ReCap cannot import a scan with an index packet
            Assert.Equal(fields, BitConverter.ToUInt16(section, at + 4));
            int data = at + 6 + 2 * fields;
            for (int f = 0; f < fields; f++)
            {
                int n = BitConverter.ToUInt16(section, at + 6 + 2 * f);
                streams[f].AddRange(section[data..(data + n)]);
                data += n;
            }
        }
        Assert.Equal(section.Length, at);
        Assert.Equal(0, BitConverter.ToInt64(header, 24));
        return streams.Select(s => s.ToArray()).ToArray();
    }

    public static float[] Floats(byte[] b) => Enumerable.Range(0, b.Length / 4).Select(i => BitConverter.ToSingle(b, 4 * i)).ToArray();
}

internal sealed class TempFolder : IDisposable
{
    public string Path { get; } = Directory.CreateTempSubdirectory("pointprep-test-").FullName;
    public string this[string name] => System.IO.Path.Combine(Path, name);
    public void Dispose() => Directory.Delete(Path, recursive: true);
}

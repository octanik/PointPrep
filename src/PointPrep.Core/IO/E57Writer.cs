using System.Buffers.Binary;
using System.Globalization;
using System.Text;
using PointPrep.Core.Geometry;

namespace PointPrep.Core.IO;

/// <summary>One scan position. Points are in the scan's own frame and <paramref name="Pose"/> maps them to the file frame.</summary>
public sealed record E57Scan(string Name, PointCloud Cloud, RigidTransform Pose)
{
    public Guid Id { get; } = Guid.NewGuid();
}

/// <summary>
/// Equirectangular JPEG (360° × 180°). In the image frame +X is the centre of the picture, +Y is to the left and +Z is up,
/// as the spherical representation of the standard defines.
/// </summary>
public sealed record E57Panorama(string Name, byte[] Jpeg, int Width, int Height, RigidTransform Pose, Guid ScanId);

/// <summary>
/// Writes ASTM E2807 (E57 1.0) files without external libraries: xyz and intensity as single floats, optional 8 bit RGB,
/// and spherical images linked to their scans.
/// </summary>
public static class E57Writer
{
    private const int PacketRecords = 3000; // at most 19 B per record keeps a packet below the 64 KiB limit

    public static void Write(string path, IReadOnlyList<E57Scan> scans, IReadOnlyList<E57Panorama> panoramas)
    {
        // Written next to the target first: a failed export never leaves a broken file under the final name.
        string temp = path + ".partial";
        try
        {
            using (var file = new PagedWriter(temp))
            {
                file.Write(new byte[48]);
                var pointOffsets = scans.Select(s => WritePoints(file, s.Cloud)).ToList();
                var imageOffsets = panoramas.Select(p => WriteBlob(file, p.Jpeg)).ToList();
                file.Align();
                long xmlOffset = file.PhysicalPosition;
                var xml = Encoding.UTF8.GetBytes(BuildXml(scans, pointOffsets, panoramas, imageOffsets));
                file.Write(xml);
                file.Finish(xmlOffset, xml.Length);
            }
            File.Move(temp, path, overwrite: true);
        }
        finally
        {
            File.Delete(temp);
        }
    }

    // ---------------- Binary sections ----------------

    private static long WritePoints(PagedWriter file, PointCloud cloud)
    {
        file.Align();
        long section = file.PhysicalPosition, start = file.Position;
        int fields = cloud.Rgb != null ? 7 : 4, recordSize = cloud.Rgb != null ? 19 : 16;

        int PacketLength(int records) => (6 + 2 * fields + records * recordSize + 3) & ~3;
        long dataLength = 0;
        for (int i = 0; i < cloud.Count; i += PacketRecords) dataLength += PacketLength(Math.Min(PacketRecords, cloud.Count - i));
        long firstPacket = PagedWriter.ToPhysical(start + 32), index = PagedWriter.ToPhysical(start + 32 + dataLength);

        var header = new byte[32];
        header[0] = 1;
        BinaryPrimitives.WriteInt64LittleEndian(header.AsSpan(8), 32 + dataLength + 32);
        BinaryPrimitives.WriteInt64LittleEndian(header.AsSpan(16), firstPacket);
        BinaryPrimitives.WriteInt64LittleEndian(header.AsSpan(24), index);
        file.Write(header);

        for (int first = 0; first < cloud.Count; first += PacketRecords)
        {
            int n = Math.Min(PacketRecords, cloud.Count - first);
            var packet = new byte[PacketLength(n)];
            packet[0] = 1;
            BinaryPrimitives.WriteUInt16LittleEndian(packet.AsSpan(2), (ushort)(packet.Length - 1));
            BinaryPrimitives.WriteUInt16LittleEndian(packet.AsSpan(4), (ushort)fields);
            for (int f = 0; f < fields; f++)
                BinaryPrimitives.WriteUInt16LittleEndian(packet.AsSpan(6 + 2 * f), (ushort)(f < 4 ? 4 * n : n));
            int at = 6 + 2 * fields;
            for (int f = 0; f < 4; f++)
                for (int i = first; i < first + n; i++, at += 4)
                    BinaryPrimitives.WriteSingleLittleEndian(packet.AsSpan(at), f < 3 ? cloud.Xyz[3 * i + f] : cloud.Intensity[i]);
            if (cloud.Rgb is { } rgb)
                for (int f = 0; f < 3; f++)
                    for (int i = first; i < first + n; i++) packet[at++] = rgb[3 * i + f];
            file.Write(packet);
        }

        // Index packet with a single entry: record 0 is in the first data packet.
        var indexPacket = new byte[32];
        BinaryPrimitives.WriteUInt16LittleEndian(indexPacket.AsSpan(2), 31);
        BinaryPrimitives.WriteUInt16LittleEndian(indexPacket.AsSpan(4), 1);
        BinaryPrimitives.WriteInt64LittleEndian(indexPacket.AsSpan(24), firstPacket);
        file.Write(indexPacket);
        return section;
    }

    private static long WriteBlob(PagedWriter file, byte[] data)
    {
        file.Align();
        long section = file.PhysicalPosition;
        var header = new byte[16];
        BinaryPrimitives.WriteInt64LittleEndian(header.AsSpan(8), (16L + data.Length + 3) & ~3L);
        file.Write(header);
        file.Write(data);
        file.Align();
        return section;
    }

    // ---------------- XML ----------------

    private static string BuildXml(IReadOnlyList<E57Scan> scans, List<long> points, IReadOnlyList<E57Panorama> images, List<long> blobs)
    {
        var x = new StringBuilder("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
        x.Append("<e57Root type=\"Structure\" xmlns=\"http://www.astm.org/COMMIT/E57/2010-e57-v1.0\">\n");
        Text("formatName", "ASTM E57 3D Imaging Data File");
        Text("guid", Id(Guid.NewGuid()));
        Integer("versionMajor", 1);
        Integer("versionMinor", 0);
        Text("e57LibraryVersion", "PointPrep");
        Text("coordinateMetadata", "");
        Open("creationDateTime");
        Number("dateTimeValue", (DateTime.UtcNow - new DateTime(1980, 1, 6, 0, 0, 0, DateTimeKind.Utc)).TotalSeconds + 18); // GPS time
        Integer("isAtomicClockReferenced", 0);
        Close("creationDateTime");

        x.Append("<data3D type=\"Vector\" allowHeterogeneousChildren=\"1\">\n");
        for (int s = 0; s < scans.Count; s++)
        {
            var (scan, cloud) = (scans[s], scans[s].Cloud);
            Open("vectorChild");
            Text("guid", Id(scan.Id));
            Text("name", scan.Name);
            Text("description", "Created by PointPrep");
            WritePose(scan.Pose);
            var (lo, hi) = Bounds(cloud);
            var (iLo, iHi) = cloud.Count > 0 ? (cloud.Intensity.Min(), cloud.Intensity.Max()) : (0, 0);
            Open("cartesianBounds");
            for (int a = 0; a < 3; a++)
            {
                Number("xyz"[a] + "Minimum", lo[a]);
                Number("xyz"[a] + "Maximum", hi[a]);
            }
            Close("cartesianBounds");
            Open("intensityLimits");
            Number("intensityMinimum", 0);
            Number("intensityMaximum", 1);
            Close("intensityLimits");
            if (cloud.Rgb != null)
            {
                Open("colorLimits");
                foreach (var c in (string[])["Red", "Green", "Blue"])
                {
                    Integer($"color{c}Minimum", 0);
                    Integer($"color{c}Maximum", 255);
                }
                Close("colorLimits");
            }
            x.Append($"<points type=\"CompressedVector\" fileOffset=\"{points[s]}\" recordCount=\"{cloud.Count}\">\n");
            Open("prototype");
            for (int a = 0; a < 3; a++) Single("cartesian" + "XYZ"[a], lo[a], hi[a]);
            Single("intensity", iLo, iHi);
            if (cloud.Rgb != null)
                foreach (var c in (string[])["Red", "Green", "Blue"])
                    x.Append($"<color{c} type=\"Integer\" minimum=\"0\" maximum=\"255\">0</color{c}>\n");
            Close("prototype");
            x.Append("<codecs type=\"Vector\" allowHeterogeneousChildren=\"1\"></codecs>\n</points>\n");
            Close("vectorChild");
        }
        x.Append("</data3D>\n<images2D type=\"Vector\" allowHeterogeneousChildren=\"1\">\n");
        for (int i = 0; i < images.Count; i++)
        {
            var image = images[i];
            Open("vectorChild");
            Text("guid", Id(Guid.NewGuid()));
            Text("name", image.Name);
            Text("associatedData3DGuid", Id(image.ScanId));
            WritePose(image.Pose);
            Open("sphericalRepresentation");
            x.Append($"<jpegImage type=\"Blob\" fileOffset=\"{blobs[i]}\" length=\"{image.Jpeg.Length}\"/>\n");
            Integer("imageWidth", image.Width);
            Integer("imageHeight", image.Height);
            Number("pixelWidth", 2 * Math.PI / image.Width);
            Number("pixelHeight", Math.PI / image.Height);
            Close("sphericalRepresentation");
            Close("vectorChild");
        }
        x.Append("</images2D>\n</e57Root>\n");
        return x.ToString();

        void Open(string name) => x.Append($"<{name} type=\"Structure\">\n");
        void Close(string name) => x.Append($"</{name}>\n");
        void Integer(string name, long v) => x.Append($"<{name} type=\"Integer\">{v}</{name}>\n");
        void Number(string name, double v) => x.Append($"<{name} type=\"Float\">{F(v)}</{name}>\n");
        void Text(string name, string v) =>
            x.Append($"<{name} type=\"String\"><![CDATA[{v.Replace("]]>", "]] >")}]]></{name}>\n");
        // The value must lie within the limits, otherwise strict readers reject the prototype.
        void Single(string name, float min, float max) =>
            x.Append($"<{name} type=\"Float\" precision=\"single\" minimum=\"{F(min)}\" maximum=\"{F(max)}\">{F(min)}</{name}>\n");
        void WritePose(RigidTransform t)
        {
            var q = t.ToQuaternion();
            Open("pose");
            Open("rotation");
            Number("w", q.W); Number("x", q.X); Number("y", q.Y); Number("z", q.Z);
            Close("rotation");
            Open("translation");
            Number("x", t.T.X); Number("y", t.T.Y); Number("z", t.T.Z);
            Close("translation");
            Close("pose");
        }
    }

    private static string F(double v) => v.ToString("R", CultureInfo.InvariantCulture);
    private static string Id(Guid g) => g.ToString("B");

    private static (float[] Min, float[] Max) Bounds(PointCloud c)
    {
        if (c.Count == 0) return (new float[3], new float[3]);
        float[] lo = c.Xyz[..3], hi = c.Xyz[..3];
        for (int i = 0; i < c.Xyz.Length; i++)
        {
            lo[i % 3] = Math.Min(lo[i % 3], c.Xyz[i]);
            hi[i % 3] = Math.Max(hi[i % 3], c.Xyz[i]);
        }
        return (lo, hi);
    }

    // ---------------- Paged file ----------------

    /// <summary>1024 byte pages: 1020 bytes of payload and a big-endian CRC-32C.</summary>
    private sealed class PagedWriter(string path) : IDisposable
    {
        private const int PageSize = 1024, Payload = PageSize - 4;
        private readonly FileStream _fs = new(path, FileMode.Create, FileAccess.ReadWrite, FileShare.None, 1 << 20);
        private readonly byte[] _page = new byte[PageSize];

        public long Position { get; private set; }
        public long PhysicalPosition => ToPhysical(Position);
        public static long ToPhysical(long logical) => logical / Payload * PageSize + logical % Payload;

        public void Write(ReadOnlySpan<byte> data)
        {
            while (data.Length > 0)
            {
                int at = (int)(Position % Payload), n = Math.Min(Payload - at, data.Length);
                data[..n].CopyTo(_page.AsSpan(at));
                Position += n;
                data = data[n..];
                if (at + n == Payload) Flush();
            }
        }

        public void Align()
        {
            int pad = (int)(-Position & 3);
            if (pad > 0) Write(stackalloc byte[pad]);
        }

        private void Flush()
        {
            BinaryPrimitives.WriteUInt32BigEndian(_page.AsSpan(Payload), Crc32C.Compute(_page.AsSpan(0, Payload)));
            _fs.Write(_page);
            Array.Clear(_page);
        }

        /// <summary>Pads the last page and fills in the file header on the first one.</summary>
        public void Finish(long xmlOffset, long xmlLength)
        {
            if (Position % Payload != 0) Flush();
            long length = _fs.Position;
            _fs.Position = 0;
            _fs.ReadExactly(_page);
            "ASTM-E57"u8.CopyTo(_page);
            BinaryPrimitives.WriteUInt32LittleEndian(_page.AsSpan(8), 1);
            BinaryPrimitives.WriteUInt32LittleEndian(_page.AsSpan(12), 0);
            BinaryPrimitives.WriteInt64LittleEndian(_page.AsSpan(16), length);
            BinaryPrimitives.WriteInt64LittleEndian(_page.AsSpan(24), xmlOffset);
            BinaryPrimitives.WriteInt64LittleEndian(_page.AsSpan(32), xmlLength);
            BinaryPrimitives.WriteInt64LittleEndian(_page.AsSpan(40), PageSize);
            _fs.Position = 0;
            Flush();
        }

        public void Dispose() => _fs.Dispose();
    }
}

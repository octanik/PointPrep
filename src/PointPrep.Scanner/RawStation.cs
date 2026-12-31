using System.Buffers.Binary;
using PointPrep.Core;
using PointPrep.Core.Geometry;
using PointPrep.Core.IO;

namespace PointPrep.Scanner;

/// <summary>
/// Builds the point cloud of a station from the raw data (StationN/taskN.bag): a spinning 16-ring lidar on a head that turns
/// about the vertical axis. See docs/scanner-format.md.
/// </summary>
public static class RawStation
{
    private const string PointTopic = "/vanjee_points722h", MotorTopic = "/motor/angle";
    private static readonly HashSet<string> Topics = [PointTopic, MotorTopic];

    // A return between two surfaces, where the beam hit the edge of the nearer one: the surface through its neighbours would
    // be seen at less than about 5 degrees.
    private const double MixedShare = 0.06, MixedMinimum = 0.025;

    // A station has about 370 sweeps of 19 200 values and 3 600 angles. The limits keep a damaged file from filling the memory.
    private const int MaxValues = 40_000_000, MaxAngles = 1_000_000, Sectors = 36;
    private const double MaxDistance = 1000;

    /// <summary>All measured points in the station frame (Z up), without thinning.</summary>
    /// <param name="lidar">Lidar to the head frame at angle 0, see <see cref="Calibration.Lidar"/>.</param>
    /// <exception cref="InvalidDataException">The file is damaged or does not contain a full turn of the head.</exception>
    public static PointCloud Read(string path, RigidTransform lidar)
    {
        var sweeps = new List<Sweep>();
        var motor = new List<(double, double)>();
        long values = 0;
        foreach (var m in RosBag.Read(path, Topics))
        {
            var message = new RosReader(m.Data);
            if (m.Topic == PointTopic)
            {
                sweeps.Add(ReadSweep(message));
                if ((values += sweeps[^1].Points.Length) > MaxValues) throw new InvalidDataException("There is too much raw data for one station.");
            }
            else
            {
                double time = message.HeaderTime();
                // sensor_msgs/Imu: the angle in degrees is stored as linear_acceleration.x, the other fields are zero.
                message.Skip(8 * 25);
                motor.Add((time, message.Double()));
                if (motor.Count > MaxAngles) throw new InvalidDataException("There is too much raw data for one station.");
            }
        }
        if (sweeps.Count == 0) throw new InvalidDataException($"{Path.GetFileName(path)}: no lidar points.");
        var head = new HeadAngle(motor);
        // A part of a turn would leave a part of the room out without anybody noticing.
        var seen = sweeps.Select(s => head.At(s.Time)).Where(double.IsFinite).Select(a => (int)Math.Floor((a % 360 + 360) % 360 / 360 * Sectors)).ToHashSet();
        if (seen.Count < Sectors) throw new InvalidDataException($"The raw data covers only {360 * seen.Count / Sectors} of 360 degrees.");

        var parts = new PointCloud[sweeps.Count];
        Parallel.For(0, sweeps.Count, i => parts[i] = Assemble(sweeps[i], head, lidar));
        return PointCloud.Merge(parts);
    }

    /// <param name="Columns">Firings of the rings one after another; Rings values in each.</param>
    private sealed record Sweep(double Time, int Columns, int Rings, Vec3[] Points, float[] Intensity, double[] Offset);

    private static Sweep ReadSweep(RosReader m)
    {
        double start = m.HeaderTime();
        int height = m.Int(), width = m.Int(), fieldCount = m.Int();
        var fields = new Dictionary<string, (int Offset, int Type)>();
        for (int f = 0; f < fieldCount; f++)
        {
            string name = m.Text();
            fields[name] = (m.Int(), m.Byte());
            m.Skip(4);
        }
        if (m.Byte() != 0) throw new InvalidDataException("Big-endian points are not supported.");
        int step = m.Int(), row = m.Int();
        var data = m.Bytes(m.Int()).Span;
        // Stored firing by firing: height is the number of columns and width the number of rings.
        if (height <= 0 || width <= 0 || step <= 0 || (long)step * width != row || (long)row * height != data.Length)
            throw new InvalidDataException("The points have an unknown layout.");
        int Field(string name, int type, int size) => fields.TryGetValue(name, out var f) && f.Type == type && f.Offset >= 0 && f.Offset <= step - size
            ? f.Offset : throw new InvalidDataException($"The points have no field '{name}'.");
        int x = Field("x", 7, 4), y = Field("y", 7, 4), z = Field("z", 7, 4), intensity = Field("intensity", 7, 4), stamp = Field("timestamp", 8, 8), ring = Field("ring", 4, 2);

        int n = width * height;
        var sweep = new Sweep(start, height, width, new Vec3[n], new float[n], new double[n]);
        for (int i = 0; i < n; i++)
        {
            var p = data.Slice(i * step, step);
            // Points are compared with the earlier and the later one of the same ring, so the order matters.
            if (BinaryPrimitives.ReadUInt16LittleEndian(p[ring..]) != BinaryPrimitives.ReadUInt16LittleEndian(data[(i % width * step + ring)..]))
                throw new InvalidDataException("The points have an unknown layout.");
            sweep.Points[i] = new(BinaryPrimitives.ReadSingleLittleEndian(p[x..]), BinaryPrimitives.ReadSingleLittleEndian(p[y..]),
                                  BinaryPrimitives.ReadSingleLittleEndian(p[z..]));
            sweep.Intensity[i] = BinaryPrimitives.ReadSingleLittleEndian(p[intensity..]);
            sweep.Offset[i] = BinaryPrimitives.ReadDoubleLittleEndian(p[stamp..]);
        }
        return sweep;
    }

    private static PointCloud Assemble(Sweep s, HeadAngle head, RigidTransform lidar)
    {
        var xyz = new List<float>(3 * s.Points.Length);
        var intensity = new List<float>(s.Points.Length);
        var toStation = Calibration.StationToHead.Inverse();
        double Range(int i) => i >= 0 && i < s.Points.Length && s.Points[i].LengthSquared is > 0 and var d2 && double.IsFinite(d2) ? Math.Sqrt(d2) : double.NaN;
        for (int i = 0; i < s.Points.Length; i++)
        {
            double r = Range(i);
            if (!(r < MaxDistance)) continue; // also when there is no return
            // The same ring one firing earlier and later. Comparisons with a missing neighbour are false.
            double before = r - Range(i - s.Rings), after = Range(i + s.Rings) - r, jump = Math.Max(MixedMinimum, MixedShare * r);
            if (before > jump && after > jump || before < -jump && after < -jump) continue;
            double angle = head.At(s.Time + s.Offset[i]) * Math.PI / 180;
            if (double.IsNaN(angle)) continue;
            var p = lidar.Apply(s.Points[i]);
            var (sin, cos) = Math.SinCos(angle);
            p = toStation.Rotate(new(cos * p.X + sin * p.Z, p.Y, cos * p.Z - sin * p.X));
            xyz.Add((float)p.X);
            xyz.Add((float)p.Y);
            xyz.Add((float)p.Z);
            float v = s.Intensity[i] / 255f;
            intensity.Add(float.IsFinite(v) ? Math.Clamp(v, 0, 1) : 0);
        }
        return new PointCloud([.. xyz], [.. intensity]);
    }

    /// <summary>Little-endian fields of a ROS message, one after another.</summary>
    private sealed class RosReader(ReadOnlyMemory<byte> data)
    {
        private int _at;

        public ReadOnlyMemory<byte> Bytes(int n)
        {
            if (n < 0 || n > data.Length - _at) throw new InvalidDataException("A message in the raw data is cut off.");
            _at += n;
            return data.Slice(_at - n, n);
        }

        public void Skip(int n) => Bytes(n);
        public byte Byte() => Bytes(1).Span[0];
        public int Int() => BinaryPrimitives.ReadInt32LittleEndian(Bytes(4).Span);
        public double Double() => BinaryPrimitives.ReadDoubleLittleEndian(Bytes(8).Span);
        public string Text() => System.Text.Encoding.UTF8.GetString(Bytes(Int()).Span);

        /// <summary>std_msgs/Header: sequence number, time, frame name.</summary>
        public double HeaderTime()
        {
            Skip(4);
            double time = (uint)Int() + 1e-9 * (uint)Int();
            Text();
            return time;
        }
    }
}

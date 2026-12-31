using System.Text;
using PointPrep.Core;
using PointPrep.Core.Geometry;
using PointPrep.Core.IO;
using PointPrep.Scanner;

namespace PointPrep.Tests;

public class RawDataTests(Xunit.Abstractions.ITestOutputHelper output)
{
    // ---------------- LZ4 and bag ----------------

    [Fact]
    public void Checksum_matches_the_reference_values()
    {
        Assert.Equal(0x02CC5D05u, Lz4.Checksum([]));
        Assert.Equal(0x32D153FFu, Lz4.Checksum("abc"u8));
        Assert.Equal(0xE2293B2Fu, Lz4.Checksum("Nobody inspects the spammish repetition"u8));
    }

    [Fact]
    public void Lz4_copies_overlapping_matches_from_earlier_blocks()
    {
        // Block 1: "abc" and a match of 7 at distance 3; block 2: a match of 4 at distance 10 and the last literals.
        byte[] expected = Encoding.ASCII.GetBytes("abcabcabca" + "abca" + "xyzxyz");
        byte[] first = [0x33, (byte)'a', (byte)'b', (byte)'c', 3, 0, 0x00], second = [0x00, 10, 0, 0x60, .. "xyzxyz"u8];
        byte[] frame = [.. BagFile.Frame([])[..7], .. BitConverter.GetBytes(first.Length), .. first, .. BitConverter.GetBytes(second.Length), .. second,
                        0, 0, 0, 0, .. BitConverter.GetBytes(Lz4.Checksum(expected))];
        Assert.Equal(expected, Lz4.DecodeFrame(frame, expected.Length));
    }

    [Theory, InlineData(false), InlineData(true)]
    public void Damaged_lz4_is_always_noticed(bool stored)
    {
        byte[] data = Encoding.ASCII.GetBytes(string.Concat(Enumerable.Range(0, 60).Select(i => $"{i} ")));
        byte[] frame = BagFile.Frame(data, stored);
        Assert.Equal(data, Lz4.DecodeFrame(frame, data.Length));
        Assert.Throws<InvalidDataException>(() => Lz4.DecodeFrame(frame, data.Length + 1));
        Assert.Throws<InvalidDataException>(() => Lz4.DecodeFrame(frame, data.Length - 1));
        for (int n = 0; n < frame.Length; n++) Assert.Throws<InvalidDataException>(() => Lz4.DecodeFrame(frame.AsSpan(0, n), data.Length));
        for (int i = 0; i < frame.Length; i++)
        {
            var broken = (byte[])frame.Clone();
            broken[i] ^= 0x15;
            Assert.Throws<InvalidDataException>(() => Lz4.DecodeFrame(broken, data.Length));
        }
    }

    [Theory, InlineData(false), InlineData(true)]
    public void Bag_messages_are_read_and_damage_is_noticed(bool lz4)
    {
        var bag = new BagFile { Lz4 = lz4 };
        bag.Add("/a", "x/A", 1.25, [1, 2, 3]);
        bag.Add("/b", "x/B", 2.5, []);
        bag.Add("/a", "x/A", 3, [4]);
        using var folder = new TempFolder();
        byte[] file = bag.ToArray();
        List<RosMessage> Read(byte[] bytes, HashSet<string>? topics = null)
        {
            File.WriteAllBytes(folder["t.bag"], bytes);
            return RosBag.Read(folder["t.bag"], topics).ToList();
        }
        var all = Read(file);
        Assert.Equal([("/a", "x/A", 1.25), ("/b", "x/B", 2.5), ("/a", "x/A", 3.0)], all.Select(m => (m.Topic, m.Type, m.Time)));
        Assert.Equal([1, 2, 3], all[0].Data.ToArray());
        Assert.Single(Read(file, ["/b"]));

        Assert.Throws<InvalidDataException>(() => Read(bag.ToArray(finished: false)));
        // Cut anywhere before the index: 28 bytes here.
        for (int n = 0; n < file.Length - 28; n++) Assert.Throws<InvalidDataException>(() => Read(file[..n]));
    }

    // ---------------- Head angle ----------------

    [Fact]
    public void Angle_is_smooth_between_the_steps_of_the_encoder()
    {
        // At rest, a slow start, 12 degrees per second, a slow stop; reported every 8 ms in steps of 0.1 degrees.
        double Truth(double t) => t < 1 ? 0 : t < 2 ? 6 * (t - 1) * (t - 1) : t < 31 ? 6 + 12 * (t - 2) : t < 32 ? 360 - 6 * (32 - t) * (32 - t) : 360;
        var samples = Enumerable.Range(0, 4200).Select(i => 0.008 * i).Select(t => (t, Math.Round(Truth(t), 1))).ToArray();
        var head = new HeadAngle(samples);
        Assert.Equal(360, head.Range, 0.11);
        Assert.InRange(head.Start, 1, 1.2);
        for (double t = 2.1; t < 30.9; t += 0.0137) Assert.Equal(Truth(t), head.At(t), 0.03);
        for (double t = head.Start; t < head.End; t += 0.0137) Assert.Equal(Truth(t), head.At(t), 0.08);
        Assert.True(double.IsNaN(head.At(0.5)) && double.IsNaN(head.At(32.5)));

        // A missing piece of data is not guessed, and the zero may be anywhere.
        var gap = samples.Where(s => s.t is < 10 or > 10.5).ToArray();
        var broken = new HeadAngle(gap);
        Assert.True(double.IsNaN(broken.At(10.2)));
        Assert.Equal(Truth(10.504), broken.At(gap.First(s => s.t > 10.2).t), 0.06);
        var shifted = new HeadAngle(samples.Select(s => (s.t, (s.Item2 + 200) % 360)));
        Assert.Equal(Truth(20) + 200, shifted.At(20), 0.03);
        Assert.Throws<InvalidDataException>(() => new HeadAngle(samples.Take(100)));
    }

    // ---------------- Assembly ----------------

    private static readonly RigidTransform Lidar = RigidTransform.FromRotationVector(new(0, 0, 0.05), new(0.001, 0, 0.046))
                                                   * RigidTransform.FromRotationVector(new(0.02, 0, 0), Vec3.Zero);
    private const string LidarJson = "\"theta_vec\":[0.02,0,0.05],\"trans_vec\":[0.001,0,0.046]";

    private static readonly Lazy<byte[]> RoomBag = new(() => ScanRoom(160).ToArray());

    /// <summary>A lidar in a 4 × 3 × 2.5 m room (station frame, Z up), as the scanner records it.</summary>
    private static BagFile ScanRoom(int sweeps, bool ringsFirst = false, LidarCorrection beam = default)
    {
        const int rings = 16, columns = 400;
        const double speed = 24;
        var bag = new BagFile { Lz4 = true };
        double Angle(double t) => Math.Clamp(speed * (t - 0.5), 0, 360);
        for (double t = 0; t < 16.5; t += 0.008) bag.AddAngle(1000 + t, Math.Round(Angle(t), 1));
        for (int sweep = 0; sweep < sweeps; sweep++)
        {
            double start = 0.1 + 0.1 * sweep;
            var points = Enumerable.Range(0, rings * columns).Select(i =>
            {
                double offset = 0.1 * i / (rings * columns), azimuth = 2 * Math.PI * (i / rings) / columns, elevation = (-10 + 2.6 * (i % rings)) * Math.PI / 180;
                Vec3 Beam(double e) => new(Math.Cos(e) * Math.Cos(azimuth), Math.Cos(e) * Math.Sin(azimuth), Math.Sin(e));
                var turn = RigidTransform.FromRotationVector(new(0, beam.Head(Angle(start + offset) * Math.PI / 180), 0), Vec3.Zero);
                var toStation = Calibration.StationToHead.Inverse() * turn * Lidar;
                double range = InRoom(toStation.Apply(new(0, 0, beam.Shift)), toStation.Rotate(Beam(elevation + beam.Elevation)));
                return i % 97 == 0 ? (new Vec3(double.NaN, double.NaN, double.NaN), 0f, offset) : (Beam(elevation) * range, 51f, offset);
            }).ToArray();
            bag.AddSweep(1000 + start, rings, points, ringsFirst);
        }
        return bag;
    }

    private static readonly Box3 Room = new(new(-1.5, -1, -1.2), new(2.5, 2, 1.3));

    private static double InRoom(Vec3 from, Vec3 direction) => Enumerable.Range(0, 3)
        .Min(a => direction[a] == 0 ? double.MaxValue : ((direction[a] > 0 ? Room.Max : Room.Min)[a] - from[a]) / direction[a]);

    private static double OffTheWalls(Vec3 p) => Enumerable.Range(0, 3).Min(a => Math.Min(Math.Abs(p[a] - Room.Min[a]), Math.Abs(p[a] - Room.Max[a])));

    [Fact]
    public void Turning_lidar_gives_the_room_in_the_station_frame()
    {
        using var folder = new TempFolder();
        File.WriteAllBytes(folder["t.bag"], RoomBag.Value);
        var cloud = RawStation.Read(folder["t.bag"]).Points(Lidar);
        Assert.InRange(cloud.Count, 850_000, 1_030_000);
        var errors = Enumerable.Range(0, cloud.Count).Select(i => OffTheWalls(cloud[i])).Order().ToArray();
        output.WriteLine($"median {errors[errors.Length / 2] * 1000:F2} mm, 99 % {errors[errors.Length * 99 / 100] * 1000:F2} mm, max {errors[^1] * 1000:F2} mm");
        Assert.True(errors[errors.Length * 99 / 100] < 0.0015);
        Assert.True(Enumerable.Range(0, cloud.Count).All(i => cloud.Intensity[i] == 0.2f));
        var bounds = cloud.TypicalBounds();
        Assert.True((bounds.Min - Room.Min).Length < 0.01 && (bounds.Max - Room.Max).Length < 0.01);

        Assert.Throws<InvalidDataException>(() =>
        {
            var empty = new BagFile();
            empty.AddAngle(1, 0);
            File.WriteAllBytes(folder["t.bag"], empty.ToArray());
            RawStation.Read(folder["t.bag"]);
        });
    }

    [Fact]
    public void Error_of_the_calibration_is_found_from_the_scan_itself()
    {
        using var folder = new TempFolder();
        var truth = new LidarCorrection(0.013, -0.003, -0.0012, 0.0008);
        File.WriteAllBytes(folder["t.bag"], ScanRoom(160, beam: truth).ToArray());
        var station = RawStation.Read(folder["t.bag"]);
        double Worst(PointCloud c) => Enumerable.Range(0, c.Count).Select(i => OffTheWalls(c[i])).Order().ElementAt(c.Count * 95 / 100);
        Assert.True(Worst(station.Points(Lidar)) > 0.004);

        var refiner = new LidarRefiner(Lidar);
        Assert.Null(refiner.Solve());
        refiner.Add(station);
        var r = refiner.Solve()!;
        output.WriteLine($"{r}, 95 % of points {Worst(station.Points(Lidar, r.Correction)) * 1000:F2} mm");
        Assert.Equal(truth.Shift, r.Correction.Shift, 0.0005);
        Assert.Equal(truth.Elevation, r.Correction.Elevation, 0.0003);
        Assert.Equal(truth.TurnCos, r.Correction.TurnCos, 0.0001);
        Assert.Equal(truth.TurnSin, r.Correction.TurnSin, 0.0001);
        Assert.True(r.Before > 0.008 && r.After < 0.001);
        Assert.True(Worst(station.Points(Lidar, r.Correction)) < 0.001);
    }

    [Fact]
    public void Project_uses_the_raw_data_when_it_is_whole()
    {
        using var folder = new TempFolder();
        string filtered = Directory.CreateDirectory(folder["filtered"]).FullName, calibration = Directory.CreateDirectory(folder["calibration"]).FullName;
        string bag = Path.Combine(Directory.CreateDirectory(folder["Station1"]).FullName, "task1.bag");
        void Calibrate(string lidar) => File.WriteAllText(Path.Combine(calibration, "calib.json"), "{\"camera_info\":{},\"out_put\":{}," + lidar + "}");
        void Pcd(int points)
        {
            using var w = new BinaryWriter(File.Create(Path.Combine(filtered, "filter1.pcd")));
            w.Write(Encoding.ASCII.GetBytes($"FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nPOINTS {points}\nDATA binary\n"));
            for (int i = 0; i < 4 * 7; i++) w.Write(1f);
        }
        Station Open(PointSource source = PointSource.Raw) => Assert.Single(ScanProject.Open(folder.Path, source).Stations);
        void Falls(string reason)
        {
            var s = Open();
            Assert.Equal(7, s.Cloud.Count);
            Assert.Contains(reason, s.RawProblem);
        }

        Pcd(7);
        Calibrate(LidarJson);
        Falls("missing");
        File.WriteAllBytes(bag, RoomBag.Value);
        var raw = Open();
        Assert.Null(raw.RawProblem);
        Assert.InRange(raw.Cloud.Count, 100_000, 900_000);
        Assert.True(Enumerable.Range(0, raw.Cloud.Count).Count(i => OffTheWalls(raw.Cloud[i]) > 0.002) < 0.01 * raw.Cloud.Count);
        Assert.Equal(7, Open(PointSource.Filtered).Cloud.Count);
        // The test room has few raw points for its size, a real scan about doubles.
        Assert.True(ScanProject.Open(folder.Path, PointSource.Raw, ScanProject.DenseSpacing).Stations[0].Cloud.Count > 1.1 * raw.Cloud.Count);

        // The points of the scanner are not needed then, and the raw data is not needed for them.
        Pcd(1000);
        Assert.Null(Open().RawProblem);
        Assert.Throws<InvalidDataException>(() => Open(PointSource.Filtered));
        Pcd(7);
        foreach (string bad in (string[])["\"theta_vec\":[0.02,0],\"trans_vec\":[0,0,0]", "\"theta_vec\":[0,0,0],\"trans_vec\":[0,1e40,0]", "\"theta_vec\":\"x\""])
        {
            Calibrate(bad);
            Falls("calibration");
            Assert.Null(Open(PointSource.Filtered).RawProblem);
        }

        // Half of the turn, points in another order, and a file that is cut off.
        Calibrate(LidarJson);
        File.WriteAllBytes(bag, ScanRoom(80).ToArray());
        Falls("of 360 degrees");
        File.WriteAllBytes(bag, ScanRoom(3, ringsFirst: true).ToArray());
        Falls("unknown layout");
        File.WriteAllBytes(bag, RoomBag.Value[..^1000]);
        Falls("cut off");
    }

    // ---------------- Thinning ----------------

    [Fact]
    public void Something_thin_with_few_points_does_not_move_to_the_surface_behind()
    {
        // Seven returns from a wire at one metre and a dense wall 20 mm behind it.
        var points = new List<Vec3>();
        for (int i = -3; i <= 3; i++) points.Add(new(1, 0, 0.0015 * i));
        for (double y = -0.03; y <= 0.03; y += 0.0012)
            for (double z = -0.03; z <= 0.03; z += 0.0012)
                if (Math.Abs(y) > 0.007) points.Add(new(1.02, y, z));
        var thin = SurfaceThinner.Thin(new PointCloud([.. points.SelectMany(p => new[] { (float)p.X, (float)p.Y, (float)p.Z })], new float[points.Count]), 0.005);
        var x = Enumerable.Range(0, thin.Count).Select(i => thin[i].X).ToArray();
        Assert.Contains(x, v => Math.Abs(v - 1) < 0.001);
        Assert.All(x, v => Assert.True(Math.Abs(v - 1) < 0.001 || Math.Abs(v - 1.02) < 0.001, $"{v}"));
    }

    [Theory, InlineData(0.010), InlineData(0.0169), InlineData(0.030)]
    public void Pipe_in_front_of_a_wall_keeps_its_size_and_the_noise_goes(double radius)
    {
        // Like the real scanner at one metre: 0.3 points / mm², 4 mm noise along the beam and distances in steps of 4 mm.
        const double wall = 1.3, distance = 1.0;
        var random = new Random(7);
        double Noise() => 0.004 * Math.Sqrt(-2 * Math.Log(1 - random.NextDouble())) * Math.Cos(2 * Math.PI * random.NextDouble());
        var axis = new Vec3(0, 0.3, 1).Normalized(); // a slightly leaning pipe through (distance, 0, 0)
        var points = new List<float>();
        for (int i = 0; i < 110_000; i++)
        {
            var beam = new Vec3(1, 0.6 * random.NextDouble() - 0.3, 0.6 * random.NextDouble() - 0.3).Normalized();
            Vec3 side = beam - axis * beam.Dot(axis), c = new Vec3(-distance, 0, 0) - axis * new Vec3(-distance, 0, 0).Dot(axis);
            double b = side.Dot(c), q = b * b - side.LengthSquared * (c.LengthSquared - radius * radius);
            double range = q > 0 ? (-b - Math.Sqrt(q)) / side.LengthSquared : wall / beam.X;
            var p = beam * (Math.Round((range + Noise()) / 0.004) * 0.004);
            points.AddRange([(float)p.X, (float)p.Y, (float)p.Z]);
        }
        var thin = SurfaceThinner.Thin(new PointCloud([.. points], new float[points.Count / 3]), 0.005);

        double FromAxis(Vec3 p) => (p - new Vec3(distance, 0, 0) - axis * (p - new Vec3(distance, 0, 0)).Dot(axis)).Length;
        var all = Enumerable.Range(0, thin.Count).Select(i => thin[i]).ToArray();
        double[] pipe = all.Where(p => FromAxis(p) < radius + 0.02).Select(p => FromAxis(p) - radius).ToArray();
        double[] flat = all.Where(p => p.X > wall - 0.02).Select(p => p.X - wall).ToArray();
        int between = all.Length - pipe.Length - flat.Length;
        static double Rms(double[] v) => Math.Sqrt(v.Average(x => x * x));
        output.WriteLine($"R {radius * 1000}: pipe {pipe.Length} points, mean {pipe.Average() * 1000:F2}, rms {Rms(pipe) * 1000:F2} mm; " +
                         $"wall {flat.Length}, mean {flat.Average() * 1000:F2}, rms {Rms(flat) * 1000:F2} mm; between {between}");
        Assert.True(Math.Abs(pipe.Average()) < 0.0008);
        Assert.True(Rms(pipe) < 0.002);
        Assert.True(Rms(flat) < 0.001 && Math.Abs(flat.Average()) < 0.0002);
        Assert.True(between < 0.001 * all.Length);
        // The pipe is seen over its whole length: about 0.6 m × half of the circumference in squares of 5 mm.
        Assert.True(pipe.Length > 0.6 * 0.6 * 2 * radius / (0.005 * 0.005));
    }
}

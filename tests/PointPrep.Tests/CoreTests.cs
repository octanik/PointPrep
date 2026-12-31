using System.Globalization;
using System.Text;
using PointPrep.Core;
using PointPrep.Core.Geometry;
using PointPrep.Core.IO;
using PointPrep.Core.Registration;

namespace PointPrep.Tests;

public class CoreTests
{
    [Fact]
    public void Stray_points_do_not_change_the_typical_bounds()
    {
        var xyz = new float[3 * 1000];
        for (int i = 0; i < 1000; i++) xyz[3 * i] = i / 1000f;
        (xyz[1], xyz[2]) = (50, -70); // one point far away
        var cloud = new PointCloud(xyz, new float[1000]);
        Assert.Equal((50, -70), (cloud.Bounds().Max.Y, cloud.Bounds().Min.Z));
        var box = cloud.TypicalBounds();
        Assert.Equal((0, 0), (box.Max.Y, box.Min.Z));
        Assert.InRange(box.Size.X, 0.98, 1);
    }

    private static void Close(Vec3 expected, Vec3 actual, double tolerance) =>
        Assert.True((expected - actual).Length <= tolerance, $"{actual} is {(expected - actual).Length:G3} from {expected}");

    [Fact]
    public void Crc32C_matches_the_published_check_value() => Assert.Equal(0xE3069283u, Crc32C.Compute("123456789"u8));

    [Theory]
    [InlineData(0.3, -0.2, 0.9)]
    [InlineData(3.1, 0.1, 0)]
    [InlineData(0, 3.1, 0.2)]
    [InlineData(0.1, 0, -3.1)]
    public void Transform_inverse_composition_and_quaternion_agree(double x, double y, double z)
    {
        var t = RigidTransform.FromRotationVector(new(x, y, z), new(1, -2, 3));
        Vec3 p = new(0.4, 5, -6), rotated = t.Rotate(p);
        Close(p, t.Inverse().Apply(t.Apply(p)), 1e-12);
        Close(t.Apply(t.Apply(p)), (t * t).Apply(p), 1e-12);
        Assert.Equal(new Vec3(x, y, z).Length * 180 / Math.PI, t.AngleDegrees, 6);
        var q = t.ToQuaternion();
        Vec3 v = new(q.X, q.Y, q.Z);
        Close(rotated, p + v.Cross(v.Cross(p) + p * q.W) * 2, 1e-12);
    }

    [Fact]
    public void Matrix_that_is_not_rigid_is_rejected() =>
        Assert.Throws<InvalidDataException>(() => RigidTransform.FromMatrix([2, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]));

    [Fact]
    public void KdTree_finds_the_same_neighbours_as_brute_force()
    {
        var random = new Random(3);
        var xyz = Enumerable.Range(0, 9000).Select(_ => (float)Math.Round(random.NextDouble(), 2)).ToArray(); // many ties
        var tree = new KdTree(xyz);
        for (int q = 0; q < 100; q++)
        {
            Vec3 p = new(random.NextDouble() * 1.4 - 0.2, random.NextDouble(), random.NextDouble());
            var all = Enumerable.Range(0, 3000).Select(i => (new Vec3(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]) - p).Length).Order().ToArray();
            var index = new int[8];
            var distance = new double[8];
            Assert.Equal(8, tree.Nearest(p, index, distance));
            for (int k = 0; k < 8; k++) Assert.Equal(all[k], distance[k], 9);
            Assert.Equal(8, index.Distinct().Count());
            Assert.Equal(all[0] <= 0.03, tree.Nearest(p, 0.03, out _) >= 0);
        }
    }

    [Fact]
    public void Pcd_layout_comes_from_the_header_and_broken_points_are_dropped()
    {
        using var folder = new TempFolder();
        using (var w = new BinaryWriter(File.Create(folder["a.pcd"])))
        {
            w.Write(Encoding.ASCII.GetBytes("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z ring intensity\nSIZE 4 4 4 2 4\nTYPE F F F U F\nCOUNT 1 1 1 1 1\nWIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA binary\n"));
            foreach (var (x, i) in new[] { (1f, 255f), (float.NaN, 3f), (4f, 51f) })
            {
                w.Write(x); w.Write(2f); w.Write(3f); w.Write((ushort)7); w.Write(i);
            }
        }
        var cloud = PcdReader.Read(folder["a.pcd"]);
        Assert.Equal([1f, 2, 3, 4, 2, 3], cloud.Xyz);
        Assert.Equal([1f, 0.2f], cloud.Intensity);

        File.WriteAllBytes(folder["b.pcd"], File.ReadAllBytes(folder["a.pcd"])[..^4]);
        Assert.Contains("b.pcd", Assert.Throws<InvalidDataException>(() => PcdReader.Read(folder["b.pcd"])).Message);
    }

    [Theory]
    [InlineData(0, false)]
    [InlineData(1, true)]
    [InlineData(3000, true)]
    [InlineData(7001, true)]
    [InlineData(7001, false)]
    public void E57_round_trip(int count, bool color)
    {
        var random = new Random(1);
        PointCloud Cloud(int n) => new(Enumerable.Range(0, 3 * n).Select(_ => random.NextSingle() * 10 - 5).ToArray(),
            Enumerable.Range(0, n).Select(_ => random.NextSingle()).ToArray(),
            color ? Enumerable.Range(0, 3 * n).Select(_ => (byte)random.Next(256)).ToArray() : null);
        var pose = RigidTransform.FromRotationVector(new(0.1, 0.2, 2), new(1.5, -2, 0.25));
        E57Scan[] scans = [new("First ]]> & <one>", Cloud(count), pose), new("Second", Cloud(500), RigidTransform.Identity)];
        var jpeg = new byte[5003];
        random.NextBytes(jpeg);

        using var folder = new TempFolder();
        E57Writer.Write(folder["t.e57"], scans, [new E57Panorama("Pano", jpeg, 400, 200, pose, scans[1].Id)]);
        Assert.Single(Directory.GetFiles(folder.Path)); // no temporary file is left behind

        var file = new E57TestFile(folder["t.e57"]);
        Assert.Equal(2, file.Scans.Length);
        for (int s = 0; s < 2; s++)
        {
            var streams = file.Points(file.Scans[s]);
            var cloud = scans[s].Cloud;
            Assert.Equal(color ? 7 : 4, streams.Length);
            for (int a = 0; a < 3; a++) Assert.Equal(Enumerable.Range(0, cloud.Count).Select(i => cloud.Xyz[3 * i + a]), E57TestFile.Floats(streams[a]));
            Assert.Equal(cloud.Intensity, E57TestFile.Floats(streams[3]));
            for (int c = 0; color && c < 3; c++) Assert.Equal(Enumerable.Range(0, cloud.Count).Select(i => cloud.Rgb![3 * i + c]), streams[4 + c]);
        }
        var image = Assert.Single(file.Images);
        Assert.Equal(file.Scans[1].Element("guid")!.Value, image.Element("associatedData3DGuid")!.Value);
        Assert.Equal(jpeg, file.Blob(image.Element("sphericalRepresentation")!.Element("jpegImage")!));
        Assert.Equal(-2, double.Parse(image.Element("pose")!.Element("translation")!.Element("y")!.Value, CultureInfo.InvariantCulture));
    }

    [Fact]
    public void Alignment_recovers_the_true_placement_despite_noise_and_a_moved_object()
    {
        var truth = RigidTransform.FromRotationVector(new(0.01, -0.02, 0.6), new(0.4, 0.5, 0.05));
        var fixedScan = Room(new Random(1), RigidTransform.Identity, boxAt: 0.5);
        var moving = Room(new Random(2), truth.Inverse(), boxAt: 0.8);
        var start = RigidTransform.FromRotationVector(new(0.01, 0.008, -0.012), new(0.04, -0.03, 0.02)) * truth;

        var r = new StationAligner(fixedScan).Align(moving, start);

        Assert.True(r.Improved);
        var error = truth.Inverse() * r.Transform;
        Assert.InRange(error.T.Length, 0, 0.001);
        Assert.InRange(error.AngleDegrees, 0, 0.03);
    }

    [Fact]
    public void Alignment_keeps_the_scanner_placement_when_nothing_overlaps()
    {
        var room = Room(new Random(1), RigidTransform.Identity, 0.5);
        var far = RigidTransform.Identity with { T = new(100, 0, 0) };
        var r = new StationAligner(room).Align(room, far);
        Assert.False(r.Improved);
        Assert.Equal(far, r.Transform);
    }

    /// <summary>Four walls, floor and ceiling (4 × 3 × 2.5 m) and a box, 2 mm noise.</summary>
    private static PointCloud Room(Random random, RigidTransform view, double boxAt)
    {
        var xyz = new List<float>();
        void Face(Vec3 corner, Vec3 a, Vec3 b, int n)
        {
            var normal = a.Cross(b).Normalized();
            for (int i = 0; i < n; i++)
            {
                var p = view.Apply(corner + a * random.NextDouble() + b * random.NextDouble() + normal * ((random.NextDouble() + random.NextDouble() - 1) * 0.004));
                xyz.AddRange([(float)p.X, (float)p.Y, (float)p.Z]);
            }
        }
        Vec3 x = new(4, 0, 0), y = new(0, 3, 0), z = new(0, 0, 2.5), o = new(-2, -1.5, -1);
        Face(o, x, y, 8000); Face(o + z, x, y, 8000);
        Face(o, x, z, 7000); Face(o + y, x, z, 7000);
        Face(o, y, z, 6000); Face(o + x, y, z, 6000);
        Face(new(boxAt, 0, -1), new(0.5, 0, 0), new(0, 0, 0.6), 1500);
        Face(new(boxAt, 0, -1), new(0, 0.5, 0), new(0, 0, 0.6), 1500);
        return new PointCloud([.. xyz], new float[xyz.Count / 3]);
    }
}

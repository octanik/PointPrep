using PointPrep.Core.Registration;
using PointPrep.Core;
using PointPrep.Core.Geometry;
using PointPrep.Core.Measuring;

namespace PointPrep.Tests;

public class MeasurerTests(Xunit.Abstractions.ITestOutputHelper output)
{
    /// <summary>
    /// A cupboard 967 mm wide (x) with walls of a real scan: 1.5 mm noise and 5 mm between the points. In front of the right
    /// wall runs a pipe of 42 mm, and the floor is at z = 0.
    /// </summary>
    private static readonly PointCloud Cupboard = Build();

    private static PointCloud Build()
    {
        var random = new Random(3);
        double Noise() => 0.0015 * Math.Sqrt(-2 * Math.Log(1 - random.NextDouble())) * Math.Cos(2 * Math.PI * random.NextDouble());
        var points = new List<Vec3>();
        for (double y = 0; y < 0.6; y += 0.005)
            for (double z = 0; z < 1; z += 0.005)
            {
                points.Add(new(Noise(), y, z));
                points.Add(new(0.967 + Noise() + 0.01 * (y - 0.3), y, z)); // 0.6 degrees out of parallel, right in the middle
            }
        for (double x = 0; x < 0.967; x += 0.005)
            for (double y = 0; y < 0.6; y += 0.005) points.Add(new(x, y, Noise()));
        for (double z = 0; z < 1; z += 0.004)
            for (int k = 0; k < 30; k++)
            {
                var (sin, cos) = Math.SinCos(2 * Math.PI * k / 30);
                points.Add(new(0.85 + (0.021 + Noise() / 3) * cos, 0.1 + 0.021 * sin, z));
            }
        points.Add(new(0.5, 0.3, 0.5)); // a stray point in the middle of the opening
        return new PointCloud([.. points.SelectMany(p => new[] { (float)p.X, (float)p.Y, (float)p.Z })], new float[points.Count]);
    }

    private static Vec3 At(double x, double y, double z) =>
        Cupboard[Enumerable.Range(0, Cupboard.Count).MinBy(i => (Cupboard[i] - new Vec3(x, y, z)).LengthSquared)];

    [Fact]
    public void One_click_gives_the_clear_width_whichever_point_is_hit()
    {
        var results = new List<double>();
        for (int k = 0; k < 12; k++)
        {
            var (m, _) = Measurer.Across(Cupboard, At(k % 3 * 0.001, 0.3, 0.3 + 0.03 * k), viewer: new(0.4, -1, 0.5));
            Assert.True(m!.Value.IsBetweenSurfaces);
            Assert.Equal(0.57, m.Value.Angle, 0.2);
            results.Add(m.Value.Distance);
        }
        Assert.All(results, d => Assert.Equal(0.967, d, 0.0006));

        // From the other wall the same.
        Assert.Equal(0.967, Measurer.Across(Cupboard, At(0.967, 0.3, 0.6), new(0.4, -1, 0.5)).Result!.Value.Distance, 0.0006);
        // Two clicks at different heights: still at right angles to the walls and not along the clicks.
        Assert.Equal(0.967, Measurer.Surfaces(Cupboard, At(0, 0.3, 0.2), At(0.967, 0.3, 0.8)).Result!.Value.Distance, 0.0006);
    }

    [Fact]
    public void Few_noisy_points_do_not_tilt_the_surface()
    {
        // A rough wall far from the scanner: a point per centimetre and 5.5 mm of noise.
        var random = new Random(3);
        double Noise() => 0.0055 * Math.Sqrt(-2 * Math.Log(1 - random.NextDouble())) * Math.Cos(2 * Math.PI * random.NextDouble());
        var xyz = new List<float>();
        for (int i = 0; i < 15000; i++) xyz.AddRange([(float)(1.5 * random.NextDouble()), (float)Noise(), (float)random.NextDouble()]);
        var cloud = new PointCloud([.. xyz], new float[xyz.Count / 3]);
        var tilts = Enumerable.Range(0, cloud.Count).Where(i => cloud[i].X is > 0.3 and < 1.2 && cloud[i].Z is > 0.3 and < 0.7).Take(150)
            .Select(i => SurfacePlane.FitAt(cloud, cloud[i], maxRadius: 0.4) is { } p ? Math.Acos(Math.Min(1, Math.Abs(p.Normal.Y))) * 180 / Math.PI : 90).Order().ToArray();
        output.WriteLine($"tilt: median {tilts[75]:F2}, worst {tilts[^1]:F2} degrees");
        Assert.True(tilts[^1] < 1, $"{tilts.Count(t => t >= 1)} of {tilts.Length} are tilted, the worst {tilts[^1]:F1} degrees");
    }

    [Fact]
    public void Corners_beside_a_narrow_surface_do_not_pull_it()
    {
        // The ends of a cabinet, 280 mm wide and 2000 mm apart. Other surfaces go on from their edges, to different sides.
        var random = new Random(7);
        var xyz = new List<float>();
        double Noise() => 0.0012 * Math.Sqrt(-2 * Math.Log(1 - random.NextDouble())) * Math.Cos(2 * Math.PI * random.NextDouble());
        void Add(double x, double y, double z) => xyz.AddRange([(float)(x + Noise()), (float)(y + Noise()), (float)z]);
        for (double z = 0; z < 0.7; z += 0.005)
        {
            for (double x = 0; x < 0.28; x += 0.005) { Add(x, 0, z); Add(0.28 + x, 2, z); }
            for (double d = 0; d < 0.3; d += 0.005) { Add(0, -d, z); Add(0.28, d, z); Add(0.28, 2 - d, z); Add(0.56, 2 + d, z); }
        }
        var cloud = new PointCloud([.. xyz], new float[xyz.Count / 3]);
        var errors = new List<double>();
        foreach (double x in new[] { 0.03, 0.09, 0.15, 0.21, 0.25 })
            foreach (double u in new[] { 0.31, 0.37, 0.43, 0.49, 0.53 })
                foreach (double z in new[] { 0.2, 0.35, 0.5 })
                    errors.Add(1000 * (Measurer.Surfaces(cloud, new(x, 0, z), new(u, 2, 0.35)).Result!.Value.Distance - 2));
        output.WriteLine($"error: {errors.Min():F1} ... {errors.Max():F1} mm");
        Assert.True(errors.Max(Math.Abs) < 1.5, $"error: {errors.Min():F1} ... {errors.Max():F1} mm");
    }

    [Fact]
    public void Surfaces_side_by_side_at_different_depths()
    {
        // A wall and beside it the doors of a cabinet 330 mm in front of it. Both are uneven by a millimetre and noisy.
        var random = new Random(5);
        double Noise() => 0.001 * Math.Sqrt(-2 * Math.Log(1 - random.NextDouble())) * Math.Cos(2 * Math.PI * random.NextDouble());
        double Wave(double x, double z) => 0.001 * Math.Sin(9 * x + 1) * Math.Cos(7 * z);
        var xyz = new List<float>();
        for (double x = 0; x < 2.4; x += 0.006)
            for (double z = 0; z < 0.9; z += 0.006)
                if (x is < 1.1 or > 1.2) xyz.AddRange([(float)x, (float)((x < 1.15 ? 0 : -0.33) + Wave(x, z) + Noise()), (float)z]);
        var cloud = new PointCloud([.. xyz], new float[xyz.Count / 3]);
        Vec3 Seed(double x, double z) => new(x, x < 1.15 ? 0 : -0.33, z);

        foreach (var (a, b) in new[] { (Seed(0.8, 0.3), Seed(1.4, 0.6)), (Seed(0.3, 0.7), Seed(2.1, 0.2)), (Seed(0.9, 0.5), Seed(1.9, 0.5)) })
        {
            var m = Measurer.Surfaces(cloud, a, b).Result!.Value;
            output.WriteLine($"{m.Distance * 1000:F2} mm, {m.Angle:F2} degrees");
            Assert.Equal(0.33, m.Distance, 0.003);
            // The other way round the same, and the line is where the second click was.
            Assert.Equal(m.Distance, Measurer.Surfaces(cloud, b, a).Result!.Value.Distance, 1e-6);
            Assert.True((m.To - b).Length < 0.003 && (m.Extension!.Value - a).Length < 0.003);
            Assert.True(Math.Abs((m.From - m.Extension.Value).Dot(m.Normal)) < 1e-9); // the extension runs along the surface
        }
        Assert.Null(Measurer.Across(Cupboard, At(0, 0.3, 0.5), new(0.4, -1, 0.5)).Result!.Value.Extension);
    }

    [Fact]
    public void Beam_stops_at_the_first_thing_and_problems_are_told()
    {
        var viewer = new Vec3(0.4, -1, 0.5);
        var (pipe, _) = Measurer.Across(Cupboard, At(0, 0.1, 0.5), viewer);
        Assert.Equal(0.829, pipe!.Value.Distance, 0.004);
        Assert.False(pipe.Value.IsBetweenSurfaces);

        // Hidden by the crop: it is not seen, so it is not measured either.
        var (wall, _) = Measurer.Across(Cupboard, At(0, 0.1, 0.5), viewer, new Box3(new(-1, -1, -1), new(0.5, 1, 2)));
        Assert.Null(wall);
        Assert.Equal(MeasureProblem.NothingOpposite, Measurer.Across(Cupboard, At(0.5, 0.3, 0), new(0.5, 0.3, 1)).Problem); // no ceiling
        Assert.Equal(MeasureProblem.NotFlat, Measurer.Across(Cupboard, At(0.5, 0.3, 0.5), viewer).Problem);
        Assert.Equal(MeasureProblem.NotParallel, Measurer.Surfaces(Cupboard, At(0, 0.3, 0.5), At(0.5, 0.3, 0)).Problem);
        Assert.Equal(5, Measurer.Points(new(0, 3, 0), new(4, 0, 0)).Distance);
    }
}

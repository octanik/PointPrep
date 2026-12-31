using PointPrep.Core;
using PointPrep.Core.Geometry;
using PointPrep.Core.Measuring;

namespace PointPrep.Tests;

public class MeasurerTests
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

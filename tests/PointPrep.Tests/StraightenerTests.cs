using PointPrep.Core;
using PointPrep.Core.Geometry;
using PointPrep.Core.Registration;

namespace PointPrep.Tests;

public class StraightenerTests
{
    private static readonly RigidTransform Crooked =
        RigidTransform.FromRotationVector(new(0.03, -0.05, 0), new(0.3, -0.2, 0.1)) * Straightener.Turn(-17);

    /// <summary>A 4 × 3 × 2.5 m room with a table and a slanted panel, 3 mm noise, then turned and tilted.</summary>
    private static readonly Lazy<PointCloud> Room = new(() =>
    {
        var random = new Random(5);
        var points = new List<Vec3>();
        void Rectangle(Vec3 corner, Vec3 u, Vec3 v, int n)
        {
            var normal = u.Cross(v).Normalized();
            for (int i = 0; i < n; i++)
                points.Add(corner + u * random.NextDouble() + v * random.NextDouble()
                           + normal * (0.003 * Math.Sqrt(-2 * Math.Log(1 - random.NextDouble())) * Math.Cos(2 * Math.PI * random.NextDouble())));
        }
        Rectangle(new(0, 0, 0), new(4, 0, 0), new(0, 3, 0), 40000);
        Rectangle(new(0, 0, 0), new(4, 0, 0), new(0, 0, 2.5), 30000);
        Rectangle(new(0, 0, 0), new(0, 3, 0), new(0, 0, 2.5), 30000);
        Rectangle(new(1, 1, 0.7), new(1.2, 0, 0), new(0, 0.6, 0), 20000);
        Rectangle(new(2.5, 1.5, 0), new(0.8, 0.5, 0), new(0, 0, 1.5), 8000); // 32 degrees off the walls
        return new PointCloud(points.SelectMany(p => { var q = Crooked.Apply(p); return new[] { (float)q.X, (float)q.Y, (float)q.Z }; }).ToArray(),
                              new float[points.Count]);
    });

    [Fact]
    public void Room_is_levelled_and_turned_to_its_walls()
    {
        var s = Straightener.Find(Room.Value)!.Value;
        Assert.True(s.Walls);
        Assert.Equal(17, s.TurnDegrees, 0.3);
        var residual = s.Rotation * Crooked;
        Assert.True(residual.AngleDegrees < 0.1, $"{residual.AngleDegrees:F3} degrees left");
        Assert.Equal(Vec3.Zero, s.Rotation.T);
    }

    [Fact]
    public void Floor_and_wall_are_fitted_from_one_point()
    {
        var floor = SurfacePlane.FitAt(Room.Value, Crooked.Apply(new(3.3, 0.8, 0.004)))!.Value;
        Assert.True((Straightener.Level(floor.Normal) * Crooked).R2 is { Z: > 0.9999995 }, "within 0.06 degrees of level");
        Assert.True(Math.Abs(Crooked.Inverse().Apply(floor.Point).Z) < 0.001);

        var wall = SurfacePlane.FitAt(Room.Value, Crooked.Apply(new(2, 0, 1.4)))!.Value;
        var normal = Straightener.Level(Crooked.Rotate(Vec3.Unit(2))).Rotate(wall.Normal);
        Assert.Equal(17, Straightener.TurnToAxis(normal), 0.3);
    }

    [Fact]
    public void Edges_and_empty_space_give_no_plane()
    {
        Assert.Null(SurfacePlane.FitAt(Room.Value, Crooked.Apply(new(2, 0, 0))));
        Assert.Null(SurfacePlane.FitAt(Room.Value, Crooked.Apply(new(3.5, 2.5, 1.5))));
    }

    [Fact]
    public void Without_floors_or_a_wall_direction_nothing_is_guessed()
    {
        var random = new Random(1);
        PointCloud Sampled(Func<double, double, Vec3> surface) => new(Enumerable.Range(0, 60000)
            .Select(_ => surface(random.NextDouble(), random.NextDouble())).SelectMany(p => new[] { (float)p.X, (float)p.Y, (float)p.Z }).ToArray(), new float[60000]);
        // A standing cylinder on its own: no level surface.
        Vec3 Cylinder(double u, double v) => new(Math.Cos(2 * Math.PI * u), Math.Sin(2 * Math.PI * u), 2 * v);
        Assert.Null(Straightener.Find(Sampled(Cylinder)));
        // With a floor: level, but its wall has no main direction.
        var s = Straightener.Find(PointCloud.Merge([Sampled(Cylinder), Sampled((u, v) => new(2 * u - 1, 2 * v - 1, 0))]))!.Value;
        Assert.False(s.Walls);
        Assert.True(s.TiltDegrees < 0.05 && s.TurnDegrees == 0);
    }

    [Theory, InlineData(90), InlineData(-90), InlineData(180), InlineData(270)]
    public void Quarter_turns_are_exact(double degrees)
    {
        var p = Straightener.Turn(degrees).Rotate(new(1, 0, 0));
        Assert.Equal(1, Math.Abs(p.X) + Math.Abs(p.Y));
        double a = degrees * Math.PI / 180;
        Assert.True((p - new Vec3(Math.Cos(a), Math.Sin(a), 0)).Length < 1e-12);
    }
}

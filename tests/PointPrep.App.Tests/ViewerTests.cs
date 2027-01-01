using System.Numerics;
using PointPrep.Core;
using PointPrep.Core.Geometry;
using PointPrep.Viewer;

namespace PointPrep.App.Tests;

public class ViewerTests
{
    private const double W = 800, H = 600;
    private static readonly Box3 Box = new(new(-1, -2, 0), new(1, 2, 3));

    private static OrbitCamera Camera(bool orthographic)
    {
        var camera = new OrbitCamera { Orthographic = orthographic, Yaw = -0.8f, Pitch = 0.6f };
        camera.Fit(Box, W, H);
        return camera;
    }

    [Theory, InlineData(false), InlineData(true)]
    public void Ray_goes_through_the_projected_point(bool orthographic)
    {
        var camera = Camera(orthographic);
        for (int i = 0; i < 8; i++)
        {
            var p = Box.Corner(i);
            var (x, y) = camera.Project(p, W, H)!.Value;
            Assert.True(x is > 0 and < W && y is > 0 and < H, "Fit shows the whole box");
            var ray = camera.Ray(x, y, W, H);
            var v = p - ray.Origin;
            Assert.True((v - ray.Direction * v.Dot(ray.Direction)).Length < 0.002);
        }
    }

    [Theory, InlineData(false), InlineData(true)]
    public void Line_is_cut_where_it_goes_behind_the_camera(bool orthographic)
    {
        var camera = Camera(orthographic);
        Vec3 a = Box.Corner(0), b = Box.Corner(7), eye = new(camera.Eye.X, camera.Eye.Y, camera.Eye.Z);
        var (from, to) = camera.Project(a, b, W, H)!.Value;
        Assert.Equal(camera.Project(a, W, H)!.Value, from);
        Assert.Equal(camera.Project(b, W, H)!.Value, to);
        if (orthographic) return;
        // The other end is behind the viewer: the line still leaves in the right direction.
        var behind = eye + (eye - a) + new Vec3(0, 0, 0.5);
        var s = camera.Project(a, behind, W, H)!.Value;
        Assert.Equal(from, s.From);
        var between = camera.Project(a + (behind - a) * 0.4, W, H)!.Value;
        double cross = (s.To.X - s.From.X) * (between.Y - s.From.Y) - (s.To.Y - s.From.Y) * (between.X - s.From.X);
        Assert.True(Math.Abs(cross) < 0.01 * Math.Max(1, Math.Abs(s.To.X - s.From.X) + Math.Abs(s.To.Y - s.From.Y)));
        Assert.Null(camera.Project(behind, behind, W, H));
    }

    [Theory, InlineData(false), InlineData(true)]
    public void Every_face_follows_the_mouse_along_its_own_axis(bool orthographic)
    {
        var camera = Camera(orthographic);
        for (int grip = 0; grip < 6; grip++)
        {
            int axis = grip / 2;
            var from = BoxDrag.GripPosition(Box, grip);
            var drag = new BoxDrag(Box, grip, RayTo(camera, from), Forward(camera));
            drag.MoveTo(RayTo(camera, from + Vec3.Unit(axis) * 0.3));
            for (int a = 0; a < 3; a++)
            {
                Assert.Equal(Box.Min[a] + (grip == 2 * a ? 0.3 : 0), drag.Box.Min[a], 0.003);
                Assert.Equal(Box.Max[a] + (grip == 2 * a + 1 ? 0.3 : 0), drag.Box.Max[a], 0.003);
            }
        }
    }

    [Fact]
    public void Face_dragged_past_the_opposite_one_turns_the_box()
    {
        var camera = Camera(false);
        var drag = new BoxDrag(Box, 0, RayTo(camera, BoxDrag.GripPosition(Box, 0)), Forward(camera));
        drag.MoveTo(RayTo(camera, Box.Center + new Vec3(2, 0, 0)));
        Assert.Equal(1, drag.Grip);
        Assert.Equal(1, drag.Box.Min.X, 0.003);
        Assert.Equal(2, drag.Box.Max.X, 0.003);
        drag.MoveTo(RayTo(camera, Box.Center + new Vec3(-0.5, 0, 0)));
        Assert.Equal((0, 1.0), (drag.Grip, drag.Box.Max.X));
    }

    [Fact]
    public void Move_grip_keeps_the_size_and_an_axis_seen_end_on_does_not_move()
    {
        var camera = Camera(true);
        camera.LookFrom(Vec3.Unit(2));
        var drag = new BoxDrag(Box, BoxDrag.MoveGrip, RayTo(camera, Box.Center), Forward(camera));
        drag.MoveTo(RayTo(camera, Box.Center + new Vec3(0.5, -0.25, 0)));
        Assert.True((drag.Box.Center - Box.Center - new Vec3(0.5, -0.25, 0)).Length < 0.003);
        Assert.True((drag.Box.Size - Box.Size).Length < 1e-9);

        var top = new BoxDrag(Box, 5, RayTo(camera, Box.Center), Forward(camera));
        top.MoveTo(RayTo(camera, Box.Center + new Vec3(0.5, 0, 0)));
        Assert.Equal(Box, top.Box);
    }

    [Theory, InlineData(false), InlineData(true)]
    public void Click_picks_the_nearest_visible_point(bool orthographic)
    {
        var camera = Camera(orthographic);
        // Two points behind each other in the middle of the view, one elsewhere.
        Vec3 f = Forward(camera), front = Box.Center - f, back = Box.Center + f;
        float[] xyz = [.. new[] { back, front, Box.Corner(0) }.SelectMany(p => new[] { (float)p.X, (float)p.Y, (float)p.Z })];
        var cloud = new PointCloud(xyz, new float[3]);
        int Pick(double x, double y, Box3? crop) => PointPicker.Pick(cloud, camera.ViewProjection(W, H), W, H, x, y, crop);
        Assert.Equal(1, Pick(W / 2 + 3, H / 2 - 3, null));
        Assert.Equal(0, Pick(W / 2, H / 2, new Box3(back, back).Expanded(0.1))); // the front one is hidden
        Assert.Equal(-1, Pick(W / 2 + 20, H / 2, null));
    }

    [Theory, InlineData(false), InlineData(true)]
    public void Point_beside_the_cursor_does_not_hide_the_one_under_it(bool orthographic)
    {
        var camera = Camera(orthographic);
        Vec3 f = Forward(camera), under = Box.Center + f, near = Box.Center - f;
        // Moved sideways until it is 5 pixels from the middle.
        var side = f.Cross(Vec3.Unit(2)).Normalized();
        double pixels = camera.Project(near + side * 0.1, W, H)!.Value.X - W / 2;
        near += side * (0.1 * 5 / pixels);
        var cloud = new PointCloud([(float)near.X, (float)near.Y, (float)near.Z, (float)under.X, (float)under.Y, (float)under.Z], new float[2]);
        Assert.Equal(1, PointPicker.Pick(cloud, camera.ViewProjection(W, H), W, H, W / 2, H / 2, null));
        Assert.Equal(0, PointPicker.Pick(cloud, camera.ViewProjection(W, H), W, H, W / 2 + 5, H / 2, null));
    }

    [Fact]
    public void Cube_shows_the_face_that_is_looked_at_and_arrows_to_the_ones_beside_it()
    {
        var camera = Camera(false);
        foreach (var face in Enum.GetValues<CubeFace>())
        {
            var n = NavigationCubeProjection.Normal(face);
            camera.LookFrom(new(n.X, n.Y, n.Z));
            var faces = NavigationCubeProjection.Faces(camera.Rotation, 136, 136);
            Assert.Equal(face, Assert.Single(faces).Face);
            Assert.Equal(face, NavigationCubeProjection.HitTest(faces, new(68, 68)));
            Assert.Null(NavigationCubeProjection.HitTest(faces, new(5, 5)));
            var arrows = NavigationCubeProjection.Arrows(camera.Rotation, faces, 136, 136);
            Assert.Equal(4, arrows.Select(a => a.Target).Distinct().Count());
            foreach (var arrow in arrows)
            {
                // The target is on that side of the screen in the view itself.
                var t = NavigationCubeProjection.Normal(arrow.Target);
                var middle = camera.Project(Box.Center, W, H)!.Value;
                var (x, y) = camera.Project(Box.Center + new Vec3(t.X, t.Y, t.Z), W, H)!.Value;
                Assert.Equal((Math.Sign(arrow.Center.X - 68), Math.Sign(arrow.Center.Y - 68)), (Math.Sign(Math.Round(x - middle.X)), Math.Sign(Math.Round(y - middle.Y))));
            }
        }
        Assert.Equal("FRONT", NavigationCubeProjection.Label(CubeFace.NegativeY));
    }

    [Fact]
    public void Cube_seen_from_a_corner_has_three_faces_with_the_texts_on_them()
    {
        var camera = Camera(false); // from the right, the front and above
        var faces = NavigationCubeProjection.Faces(camera.Rotation, 136, 136);
        Assert.Equal([CubeFace.PositiveX, CubeFace.NegativeY, CubeFace.PositiveZ], faces.Select(f => f.Face));
        Assert.Empty(NavigationCubeProjection.Arrows(camera.Rotation, faces, 136, 136));
        foreach (var f in faces)
        {
            // Corners: bottom left, bottom right, top right, top left. The texture starts at the top left.
            double size = CubeFaceShape.TextureSize;
            Avalonia.Point[] texture = [new(0, size), new(size, size), new(size, 0), new(0, 0)];
            for (int i = 0; i < 4; i++)
            {
                var p = f.TextureTransform.Transform(texture[i]);
                Assert.Equal(f.Corners[i].X, p.X, 0.01);
                Assert.Equal(f.Corners[i].Y, p.Y, 0.01);
                Assert.InRange(p.X, 0, 136);
                Assert.InRange(p.Y, 0, 136);
            }
            Assert.Equal(f.Face, NavigationCubeProjection.HitTest(faces, f.Corners.Aggregate((a, b) => a + b) / 4));
        }
    }

    [Fact]
    public void Floor_grid_is_at_the_floor_and_at_round_coordinates()
    {
        // A floor of 8 × 4 m at Z = −1.25 and a stray point far below it.
        var xyz = new List<float>();
        for (int i = 0; i < 5000; i++) xyz.AddRange([0.33f + 8 * (i % 100) / 99f, -2.2f + 4 * (i / 100) / 49f, -1.25f]);
        xyz.AddRange([1, 1, -30]);
        var cloud = new PointCloud([.. xyz], new float[xyz.Count / 3]);
        var lines = Lines(FloorGrid.Build(cloud, cloud.TypicalBounds()));
        Assert.All(lines, l => Assert.Equal((-1.25f, -1.25f), (l.A.Z, l.B.Z)));
        // Major lines every metre, minor ones every 100 mm.
        var x = lines.Where(l => l.A.X == l.B.X).ToList();
        Assert.Equal(Enumerable.Range(-1, 12).Select(i => (float)i), x.Where(l => l.Color == FloorGrid.MajorColor).Select(l => l.A.X));
        Assert.All(x.Zip(x.Skip(1)), p => Assert.Equal(0.1, p.Second.A.X - p.First.A.X, 0.0001));
        Assert.True(x[0].A.X < 0.33 && x[^1].A.X > 8.33 && x[0].A.Y < -2.2 && x[0].B.Y > 1.8);

        var empty = Lines(FloorGrid.Build(null, default));
        Assert.Equal((-11f, 11f, 0f), (empty.Min(l => l.A.X), empty.Max(l => l.B.X), empty.Max(l => l.B.Z)));
        // The number of lines does not grow with the area.
        foreach (double size in (double[])[0.1, 3.9, 4.1, 39, 41, 399, 401, 5000])
            Assert.InRange(Lines(FloorGrid.Build(cloud, new(new(0, 0, 0), new(size, size, 0)))).Count, 50, 1000);

        static List<(Vector3 A, Vector3 B, Vector3 Color)> Lines(float[] v) => v.Chunk(12)
            .Select(l => (new Vector3(l[0], l[1], l[2]), new Vector3(l[6], l[7], l[8]), new Vector3(l[3], l[4], l[5]))).ToList();
    }

    private static ViewRay RayTo(OrbitCamera camera, Vec3 p)
    {
        var (x, y) = camera.Project(p, W, H)!.Value;
        return camera.Ray(x, y, W, H);
    }

    private static Vec3 Forward(OrbitCamera c) => new(c.Forward.X, c.Forward.Y, c.Forward.Z);
}

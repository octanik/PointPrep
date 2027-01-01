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

    [Fact]
    public void Inside_the_eye_stays_when_looking_around_and_leaving_restores_the_view()
    {
        var camera = Camera(true);
        camera.LookFrom(new(1, -1, 1));
        var outside = camera.ViewProjection(W, H);
        var eye = new Vec3(0.2, 0.3, 1.5);
        camera.Enter(eye);
        Assert.False(camera.Orthographic);
        Near(eye, camera.Eye);
        Near(new(-Math.Sqrt(0.5), Math.Sqrt(0.5), 0), camera.Forward); // the same compass direction, on the level

        // What was under the mouse stays under it.
        var seen = eye + Forward(camera) * 2;
        camera.Look(30, 20, H);
        Near(eye, camera.Eye);
        var (x, y) = camera.Project(seen, W, H)!.Value;
        Assert.Equal((W / 2 + 30, H / 2 + 20), (x, y), (a, b) => Math.Abs(a.Item1 - b.Item1) < 0.5 && Math.Abs(a.Item2 - b.Item2) < 0.5);
        camera.LookFrom(Vec3.Unit(2));
        Near(eye, camera.Eye);

        // Walking stays on the level, also when looking up; straight down forward is up on the screen.
        camera.Walk(1, 0);
        Near(eye + new Vec3(0, 1, 0), camera.Eye);
        camera.Walk(0, 0.5);
        Near(eye + new Vec3(0.5, 1, 0), camera.Eye);
        camera.Approach(0.5);
        Near(eye + new Vec3(0.5, 1, -0.5), camera.Eye);

        camera.Enter(Vec3.Zero); // to another station
        camera.Leave();
        Assert.True(camera.Orthographic);
        Assert.Equal(outside, camera.ViewProjection(W, H));
        camera.Leave();
        Assert.Equal(outside, camera.ViewProjection(W, H));

        static void Near(Vec3 expected, Vector3 actual) => Assert.True((expected - OrbitCamera.ToVec3(actual)).Length < 1e-5, $"{expected} {actual}");
    }

    [Theory, InlineData(false), InlineData(true)]
    public void Inside_the_view_turns_with_the_scene(bool down)
    {
        var camera = Camera(false);
        camera.Enter(new(0.2, 0.3, 1.5));
        if (down) camera.LookFrom(Vec3.Unit(2));
        var p = camera.Eye + camera.Forward * 2 + new Vector3(0.3f, 0.2f, 0.1f);
        var before = camera.Project(OrbitCamera.ToVec3(p), W, H)!.Value;
        var change = PointPrep.Core.Registration.Straightener.Turn(90) with { T = new(3, -2, 1) };
        camera.Follow(change);
        var after = camera.Project(change.Apply(OrbitCamera.ToVec3(p)), W, H)!.Value;
        Assert.Equal(before.X, after.X, 0.1);
        Assert.Equal(before.Y, after.Y, 0.1);
    }

    [Theory, InlineData(0, 0, 1), InlineData(1, -1, 0.2), InlineData(-0.1, 0.05, 1)]
    public void Inside_the_gaze_follows_a_tilt_and_its_undo(double x, double y, double z)
    {
        var camera = Camera(false);
        camera.Enter(new(0.2, 0.3, 1.5));
        camera.LookFrom(new(x, y, z));
        var (eye, gaze) = (OrbitCamera.ToVec3(camera.Eye), Forward(camera));
        var tilt = RigidTransform.FromRotationVector(new(0, 10 * Math.PI / 180, 0), new(1, 2, 3));
        camera.Follow(tilt);
        Assert.True((Forward(camera) - tilt.Rotate(gaze)).Length < 1e-4);
        Assert.True((OrbitCamera.ToVec3(camera.Eye) - tilt.Apply(eye)).Length < 1e-4);
        camera.Follow(tilt.Inverse());
        Assert.True((Forward(camera) - gaze).Length < 1e-4);
        Assert.True((OrbitCamera.ToVec3(camera.Eye) - eye).Length < 1e-4);
    }

    [Fact]
    public void Point_drawn_large_hides_what_is_behind_it()
    {
        var camera = Camera(false);
        camera.Enter(Vec3.Zero);
        camera.LookFrom(-Vec3.Unit(1)); // towards +Y
        // A near point 3.5 pixels beside the middle and a far one in the middle.
        double perMetre = camera.PixelsPerMetre(H);
        var cloud = new PointCloud([(float)(3.5 / perMetre), 1, 0, 0, 4, 0], new float[2]);
        int Pick(double growth, double largest, double size = 2) => PointPicker.Pick(cloud, camera.ViewProjection(W, H), W, H, W / 2, H / 2, null, size, growth, largest);
        Assert.Equal(1, Pick(0, 0));
        Assert.Equal(0, Pick(7.5, 8));
        Assert.Equal(1, Pick(7.5, 6)); // not drawn that large
        Assert.Equal(0, Pick(0, 0, 8)); // all points are large
        Assert.Equal(1, Pick(0, 0, 6));
    }

    [Theory, InlineData(0, 0), InlineData(0.7, 0), InlineData(-2.5, 1.2), InlineData(3.1, -1.5)]
    public void Photo_around_the_viewer_lies_on_the_points(double yaw, double pitch)
    {
        // A scanner that is turned and a little tilted in the scene.
        var pose = RigidTransform.FromRotationVector(new(0.1, -0.05, 2), new(3, -2, 1));
        var camera = Camera(false);
        camera.Enter(pose.T);
        camera.LookFrom(new(Math.Cos(yaw) * Math.Cos(pitch), Math.Sin(yaw) * Math.Cos(pitch), Math.Sin(pitch)));
        var t = Panorama.Triangle(camera, W, H, pose);
        foreach (var (right, up) in ((float, float)[])[(0, 0), (0.5f, 0.3f), (-0.6f, 0.4f), (0.2f, -0.5f)])
        {
            var local = pose.Inverse().Apply(OrbitCamera.ToVec3(camera.Eye) + RayOf(right, up) * 4); // seen by the scanner
            var (x, y) = camera.Project(pose.Apply(local), W, H)!.Value;
            // As the graphics card does it: the direction is interpolated between the corners.
            double a = x / W / 2, b = y / H / 2;
            var d = Corner(0) * (1 - a - b) + Corner(1) * a + Corner(2) * b;
            Assert.True((d.Normalized() - local.Normalized()).Length < 1e-5, $"{d.Normalized()} {local.Normalized()}");
        }
        Assert.Equal([-1, 1, 3, 1, -1, -3], new[] { t[0], t[1], t[6], t[7], t[12], t[13] });

        Vec3 Corner(int i) => new(t[6 * i + 3], t[6 * i + 4], t[6 * i + 5]);
        Vec3 RayOf(float right, float up) => camera.Ray((right + 1) * W / 2, (1 - up) * H / 2, W, H).Direction;
    }

    [Fact]
    public void Photo_is_transparent_where_there_is_none_but_not_where_it_is_dark()
    {
        const int width = 4, height = 60, top = 10, bottom = 15;
        var rgba = new byte[4 * width * height];
        for (int y = 0; y < height; y++)
            for (int x = 0; x < width; x++)
            {
                bool photo = y >= top && y < height - bottom && y != 30; // a black line in the middle
                for (int c = 0; c < 3; c++) rgba[4 * (y * width + x) + c] = (byte)(photo ? 90 : 4);
                rgba[4 * (y * width + x) + 3] = 255;
            }
        Panorama.ClearMissing(rgba, width, height);
        for (int y = 0; y < height; y++)
            Assert.Equal(y is >= top + 8 and < height - bottom - 8 ? 255 : 0, rgba[4 * (y * width + 2) + 3]);
    }

    private static ViewRay RayTo(OrbitCamera camera, Vec3 p)
    {
        var (x, y) = camera.Project(p, W, H)!.Value;
        return camera.Ray(x, y, W, H);
    }

    private static Vec3 Forward(OrbitCamera c) => new(c.Forward.X, c.Forward.Y, c.Forward.Z);
}

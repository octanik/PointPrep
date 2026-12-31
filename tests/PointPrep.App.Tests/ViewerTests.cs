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

    private static ViewRay RayTo(OrbitCamera camera, Vec3 p)
    {
        var (x, y) = camera.Project(p, W, H)!.Value;
        return camera.Ray(x, y, W, H);
    }

    private static Vec3 Forward(OrbitCamera c) => new(c.Forward.X, c.Forward.Y, c.Forward.Z);
}

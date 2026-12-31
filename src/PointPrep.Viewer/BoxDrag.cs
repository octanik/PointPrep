using PointPrep.Core.Geometry;

namespace PointPrep.Viewer;

/// <summary>
/// Dragging one grip of a box: 0..5 are the faces (axis = grip / 2, odd = the max side), 6 moves the box. A face follows the
/// mouse along its own axis; the move grip follows it in the plane that faces the viewer best.
/// </summary>
public sealed class BoxDrag
{
    public const int MoveGrip = 6;

    private readonly Box3 _start;
    private readonly double _opposite;
    private readonly Vec3 _planeNormal, _grabbed;

    public BoxDrag(Box3 box, int grip, ViewRay ray, Vec3 viewDirection)
    {
        (_start, Box, Grip) = (box, box, grip);
        if (grip == MoveGrip)
        {
            int axis = Enumerable.Range(0, 3).MaxBy(a => Math.Abs(viewDirection[a]));
            _planeNormal = Vec3.Unit(axis);
            _grabbed = OnPlane(ray, box.Center) ?? box.Center;
        }
        else _opposite = grip % 2 == 1 ? box.Min[grip / 2] : box.Max[grip / 2];
    }

    public Box3 Box { get; private set; }
    /// <summary>Changes to the opposite face when a face is dragged past it.</summary>
    public int Grip { get; private set; }

    public void MoveTo(ViewRay ray)
    {
        if (Grip == MoveGrip)
        {
            if (OnPlane(ray, _grabbed) is { } hit) Box = _start.Moved(hit - _grabbed);
            return;
        }
        // The point of the axis through the centre that is nearest to the mouse ray.
        int axis = Grip / 2;
        var d = Vec3.Unit(axis);
        var w = _start.Center - ray.Origin;
        double b = d.Dot(ray.Direction), den = 1 - b * b;
        if (den < 0.02) return; // looking along the axis (within about 8 degrees): the mouse does not define a position
        double v = _start.Center[axis] + (b * ray.Direction.Dot(w) - d.Dot(w)) / den;
        Box = _start.WithAxisRange(axis, _opposite, v);
        Grip = 2 * axis + (v >= _opposite ? 1 : 0);
    }

    public static Vec3 GripPosition(Box3 box, int grip) =>
        grip == MoveGrip ? box.Center : box.Center.With(grip / 2, grip % 2 == 1 ? box.Max[grip / 2] : box.Min[grip / 2]);

    private Vec3? OnPlane(ViewRay ray, Vec3 point)
    {
        double den = ray.Direction.Dot(_planeNormal);
        return Math.Abs(den) < 1e-6 ? null : ray.Origin + ray.Direction * ((point - ray.Origin).Dot(_planeNormal) / den);
    }
}

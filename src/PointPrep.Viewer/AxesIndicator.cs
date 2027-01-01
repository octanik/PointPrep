using System.Globalization;
using System.Numerics;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;
using Vector = Avalonia.Vector;

namespace PointPrep.Viewer;

/// <summary>
/// The directions of the axes as shaded arrows in a corner of the view; they turn with the view. Takes no input.
/// </summary>
public sealed class AxesIndicator : Control
{
    /// <summary>The arrows and their labels fit in a square of this size; a control of another size scales them.</summary>
    private const double DesignSize = 124;
    private const float ShaftLength = 26, ArrowLength = 38, ShaftRadius = 2.6f, HeadRadius = 6;
    private const int Segments = 24;
    private static readonly string[] Labels = ["+X", "+Y", "+Z"];
    private static readonly Color[] Colors = [.. PointCloudView.AxisColors.Select(c => Color.FromRgb(Channel(c.X * 255), Channel(c.Y * 255), Channel(c.Z * 255)))];
    private static readonly Typeface LabelFont = new(FontFamily.Default, weight: FontWeight.SemiBold);
    private static readonly Vector3 Light = Vector3.Normalize(new(-0.4f, 0.6f, 1)), Highlight = Vector3.Normalize(Light + Vector3.UnitZ);

    private sealed record Surface(int Axis, Vector3[] Corners, Vector3 Normal, Vector3 Center);
    private static readonly Surface[] Surfaces = [.. Enumerable.Range(0, 3).SelectMany(Arrow)];

    public AxesIndicator() => IsHitTestVisible = false;

    private PointCloudView? _view;
    public PointCloudView? View
    {
        get => _view;
        set
        {
            if (_view != null) _view.ViewMoved -= Follow;
            _view = value;
            if (_view != null) _view.ViewMoved += Follow;
            Follow();
        }
    }

    private Matrix4x4 _rotation = Matrix4x4.Identity;

    private void Follow()
    {
        if (_view == null || _view.Rotation == _rotation) return; // panned or zoomed
        _rotation = _view.Rotation;
        InvalidateVisual();
    }

    private static Vector3 Direction(int axis) => axis switch { 0 => Vector3.UnitX, 1 => Vector3.UnitY, _ => Vector3.UnitZ };

    /// <summary>A cylinder with a cone at its end.</summary>
    private static IEnumerable<Surface> Arrow(int axis)
    {
        var along = Direction(axis);
        var u = axis == 0 ? Vector3.UnitY : Vector3.UnitX;
        var v = Vector3.Cross(along, u);
        var ring = Enumerable.Range(0, Segments).Select(i => u * MathF.Cos(i * MathF.Tau / Segments) + v * MathF.Sin(i * MathF.Tau / Segments)).ToArray();
        Vector3 shoulder = along * ShaftLength, tip = along * ArrowLength;
        for (int i = 0; i < Segments; i++)
        {
            Vector3 a = ring[i], b = ring[(i + 1) % Segments], outward = Vector3.Normalize(a + b);
            yield return Face(outward, a * ShaftRadius, b * ShaftRadius, shoulder + b * ShaftRadius, shoulder + a * ShaftRadius);
            yield return Face(Vector3.Normalize(outward * (ArrowLength - ShaftLength) + along * HeadRadius), shoulder + a * HeadRadius, shoulder + b * HeadRadius, tip);
            // The bottom of the cone around the shaft: seen from behind.
            yield return Face(-along, shoulder + a * ShaftRadius, shoulder + b * ShaftRadius, shoulder + b * HeadRadius, shoulder + a * HeadRadius);
        }
        yield return Face(-along, [.. ring.Select(p => p * ShaftRadius)]);

        Surface Face(Vector3 normal, params Vector3[] corners) => new(axis, corners, normal, corners.Aggregate((a, b) => a + b) / corners.Length);
    }

    public override void Render(DrawingContext context)
    {
        var center = new Point(Bounds.Width / 2, Bounds.Height / 2);
        double scale = Math.Min(Bounds.Width, Bounds.Height) / DesignSize;
        if (!(scale > 0)) return;

        // From the back to the front.
        foreach (var (surface, normal) in Surfaces.Select(s => (Surface: s, Normal: Vector3.TransformNormal(s.Normal, _rotation)))
                     .Where(s => s.Normal.Z > 0.0001f).OrderBy(s => Vector3.TransformNormal(s.Surface.Center, _rotation).Z))
        {
            var color = Colors[surface.Axis];
            float shade = 0.42f + 0.58f * Math.Max(0, Vector3.Dot(normal, Light)), shine = 255 * 0.22f * MathF.Pow(Math.Max(0, Vector3.Dot(normal, Highlight)), 18);
            var brush = new SolidColorBrush(Color.FromRgb(Channel(color.R * shade + shine), Channel(color.G * shade + shine), Channel(color.B * shade + shine)));
            var corners = surface.Corners.Select(p => center + OnScreen(p) * scale).ToArray();
            // The thin line in the same colour closes the gaps that smoothing leaves between the surfaces.
            context.DrawGeometry(brush, new Pen(brush, 0.4 * scale, lineJoin: PenLineJoin.Round), new PolylineGeometry([.. corners, corners[0]], true));
        }
        for (int axis = 0; axis < 3; axis++)
        {
            var direction = OnScreen(Direction(axis));
            var label = new FormattedText(Labels[axis], CultureInfo.InvariantCulture, FlowDirection.LeftToRight, LabelFont, 12 * scale, new SolidColorBrush(Colors[axis]));
            // An axis seen end on: the text goes aside, so that it does not cover the other arrows.
            var place = center + (direction.Length < 0.15 ? new Vector(14, -14) : direction * (ArrowLength + 12)) * scale;
            context.DrawText(label, place - new Vector(label.Width / 2, label.Height / 2));
        }
    }

    private Vector OnScreen(Vector3 p)
    {
        var q = Vector3.TransformNormal(p, _rotation);
        return new(q.X, -q.Y);
    }

    private static byte Channel(float value) => (byte)Math.Clamp(value, 0, 255);
}

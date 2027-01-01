using System.Globalization;
using System.Numerics;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;
using Avalonia.Rendering;
using PointPrep.Core.Geometry;

namespace PointPrep.Viewer;

/// <summary>
/// Navigation cube: turns with the view, and a click on a face looks from its direction. When a face is seen straight on,
/// arrows turn the view 90° to the next one. The wheel and panning work over the cube as they do beside it.
/// </summary>
public sealed class NavigationCube : Control, ICustomHitTest
{
    private readonly record struct Target(CubeFace Face, CubeArrowDirection? Arrow = null);

    private const double DragThreshold = 5;
    private static readonly IBrush Light = new SolidColorBrush(Color.FromRgb(229, 233, 239));
    private static readonly IPen Edge = new Pen(new SolidColorBrush(Color.FromRgb(37, 43, 53)), 1.5, lineJoin: PenLineJoin.Round), HoverEdge = new Pen(Light, 2);
    private static readonly Typeface LabelFont = new(FontFamily.Default, weight: FontWeight.Bold);
    private static readonly Geometry ArrowShape = new PolylineGeometry([new(-6, -3.5), new(6, -3.5), new(0, 3.5), new(-6, -3.5)], true);

    private IReadOnlyList<CubeFaceShape> _faces = [];
    private IReadOnlyList<CubeArrow> _arrows = [];
    private Target? _hover, _pressed;
    private Point? _mouse;
    private Point _down;
    private bool _dragged;

    public NavigationCube() => ClipToBounds = true;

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
        Rebuild();
    }

    protected override void OnPropertyChanged(AvaloniaPropertyChangedEventArgs change)
    {
        base.OnPropertyChanged(change);
        if (change.Property == BoundsProperty) Rebuild();
    }

    private void Rebuild()
    {
        _faces = NavigationCubeProjection.Faces(_rotation, Bounds.Width, Bounds.Height);
        _arrows = NavigationCubeProjection.Arrows(_rotation, _faces, Bounds.Width, Bounds.Height);
        _hover = _mouse is { } p ? TargetAt(p) : null;
        InvalidateVisual();
    }

    private Target? TargetAt(Point p)
    {
        var at = new Vector2((float)p.X, (float)p.Y);
        if (_arrows.FirstOrDefault(a => a.Contains(at)) is { } arrow) return new(arrow.Target, arrow.Direction);
        return NavigationCubeProjection.HitTest(_faces, at) is { } face ? new(face) : null;
    }

    // The empty corners belong to the view. The edges do nothing, but a click on them must not pick a point behind the cube.
    bool ICustomHitTest.HitTest(Point p) => TargetAt(p) != null || _faces.Any(f => f.Contains(new((float)p.X, (float)p.Y)));

    // ---------------- Drawing ----------------

    public override void Render(DrawingContext context)
    {
        foreach (var face in _faces)
        {
            float shade = 0.24f + 0.10f * face.Normal.Z + 0.10f * Math.Max(0, face.Normal.Y);
            if (_hover == new Target(face.Face)) shade += _pressed == _hover ? 0.02f : 0.10f;
            byte grey = (byte)(shade * 255);
            var corners = face.Corners.Select(c => new Point(c.X, c.Y)).ToArray();
            context.DrawGeometry(new SolidColorBrush(Color.FromRgb(grey, (byte)(grey + 7), (byte)(grey + 17))), Edge, new PolylineGeometry([.. corners, corners[0]], true));
        }
        // After all the faces: the next one would draw over the common edge.
        foreach (var face in _faces)
        {
            if (_hover == new Target(face.Face))
                for (int i = 0; i < 4; i++)
                {
                    Vector2 a = face.Corners[i], b = face.Corners[(i + 1) % 4];
                    context.DrawLine(HoverEdge, new(a.X, a.Y), new(b.X, b.Y));
                }
            var label = Label(24);
            if (label.Width > 80) label = Label(24 * 80 / label.Width);
            using (context.PushTransform(face.TextureTransform))
                context.DrawText(label, new((CubeFaceShape.TextureSize - label.Width) / 2, (CubeFaceShape.TextureSize - label.Height) / 2));

            FormattedText Label(double size) =>
                new(NavigationCubeProjection.Label(face.Face), CultureInfo.InvariantCulture, FlowDirection.LeftToRight, LabelFont, size, Light);
        }
        foreach (var arrow in _arrows)
        {
            var target = new Target(arrow.Target, arrow.Direction);
            double scale = arrow.Size * 0.6 / 12;
            // Every arrow points at the cube: the one above it down.
            var place = Matrix.CreateScale(scale, scale) * Matrix.CreateRotation((int)arrow.Direction * Math.PI / 2)
                        * Matrix.CreateTranslation(arrow.Center.X, arrow.Center.Y);
            using (context.PushOpacity(_pressed == target ? 0.65 : 1))
            using (context.PushTransform(place))
                context.DrawGeometry(_hover == target ? Brushes.White : Light, null, ArrowShape);
        }
    }

    // ---------------- Mouse ----------------

    protected override void OnPointerMoved(PointerEventArgs e)
    {
        base.OnPointerMoved(e);
        var p = e.GetPosition(this);
        _mouse = p;
        if (Point.Distance(p, _down) > DragThreshold) _dragged = true;
        Hover(TargetAt(p));
    }

    protected override void OnPointerExited(PointerEventArgs e)
    {
        base.OnPointerExited(e);
        _mouse = null;
        Hover(null);
    }

    private void Hover(Target? target)
    {
        if (_hover == target) return;
        _hover = target;
        InvalidateVisual();
    }

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    {
        base.OnPointerPressed(e);
        var point = e.GetCurrentPoint(this);
        if (!point.Properties.IsLeftButtonPressed)
        {
            _view?.PressFrom(e); // the view takes the mouse and pans
            return;
        }
        if (_pressed != null || TargetAt(point.Position) is not { } target) return;
        (_pressed, _down, _dragged) = (target, point.Position, false);
        e.Pointer.Capture(this);
        e.Handled = true;
        InvalidateVisual();
    }

    protected override void OnPointerReleased(PointerReleasedEventArgs e)
    {
        base.OnPointerReleased(e);
        if (_pressed is not { } target || e.InitialPressMouseButton != MouseButton.Left) return;
        var p = e.GetPosition(this);
        bool clicked = !_dragged && Point.Distance(p, _down) <= DragThreshold && TargetAt(p) == target;
        _pressed = null;
        e.Pointer.Capture(null);
        e.Handled = true;
        InvalidateVisual();
        if (!clicked) return;
        var n = NavigationCubeProjection.Normal(target.Face);
        _view?.LookFrom(new Vec3(n.X, n.Y, n.Z));
    }

    protected override void OnPointerCaptureLost(PointerCaptureLostEventArgs e)
    {
        base.OnPointerCaptureLost(e);
        _pressed = null;
        InvalidateVisual();
    }

    protected override void OnPointerWheelChanged(PointerWheelEventArgs e)
    {
        base.OnPointerWheelChanged(e);
        if (_pressed == null) _view?.WheelFrom(e);
        e.Handled = true;
    }
}

using System.Globalization;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Media;
using Avalonia.Rendering;
using PointPrep.Core.Geometry;

namespace PointPrep.Viewer;

/// <summary>A place to look around from, with the number shown on it.</summary>
public readonly record struct Standpoint(int Number, Vec3 Place);

/// <summary>
/// Numbered circles at the scanners, also seen through the walls. A click goes inside the cloud to that place, or from one
/// place to the next. Elsewhere the mouse belongs to the view.
/// </summary>
public sealed class StationMarkers : Control, ICustomHitTest
{
    private const double Radius = 13, AtHand = 0.5; // pixels, metres
    private static readonly IBrush Fill = new SolidColorBrush(Color.FromArgb(215, 0, 71, 127)), HoverFill = new SolidColorBrush(Color.FromRgb(0, 120, 214));
    private static readonly IPen Ring = new Pen(Brushes.White, 1.5), Shadow = new Pen(new SolidColorBrush(Color.FromArgb(120, 0, 0, 0)), 4);
    private static readonly Typeface NumberFont = new(FontFamily.Default, weight: FontWeight.SemiBold);

    private int _hover = -1, _pressed = -1;

    public StationMarkers()
    {
        ClipToBounds = true;
        Cursor = new Cursor(StandardCursorType.Hand); // only over a marker: elsewhere the control is not hit
    }

    private PointCloudView? _view;
    public PointCloudView? View
    {
        get => _view;
        set
        {
            if (_view != null) _view.ViewMoved -= InvalidateVisual;
            _view = value;
            if (_view != null) _view.ViewMoved += InvalidateVisual;
            InvalidateVisual();
        }
    }

    private IReadOnlyList<Standpoint> _places = [];
    public IReadOnlyList<Standpoint> Places { get => _places; set { (_places, _hover, _pressed) = (value, -1, -1); InvalidateVisual(); } }

    /// <summary>Null behind the viewer, and for the place where the viewer already is.</summary>
    private Point? OnScreen(int i) => _view != null && !(_view.Inside && (_view.Eye - _places[i].Place).Length < AtHand)
        ? _view.Segment(_places[i].Place, _places[i].Place)?.From : null;

    private int MarkerAt(Point p)
    {
        for (int i = _places.Count - 1; i >= 0; i--) // the last one is drawn on top
            if (OnScreen(i) is { } at && Point.Distance(at, p) <= Radius + 2) return i;
        return -1;
    }

    bool ICustomHitTest.HitTest(Point p) => new Rect(Bounds.Size).Contains(p) && MarkerAt(p) >= 0;

    public override void Render(DrawingContext context)
    {
        for (int i = 0; i < _places.Count; i++)
        {
            if (OnScreen(i) is not { } at) continue;
            context.DrawEllipse(null, Shadow, at, Radius, Radius);
            context.DrawEllipse(i == _hover ? HoverFill : Fill, Ring, at, Radius, Radius);
            var text = new FormattedText(_places[i].Number.ToString(CultureInfo.InvariantCulture), CultureInfo.InvariantCulture, FlowDirection.LeftToRight, NumberFont, 13, Brushes.White);
            context.DrawText(text, new(at.X - text.Width / 2, at.Y - text.Height / 2));
        }
    }

    private void Hover(int marker)
    {
        if (_hover == marker) return;
        _hover = marker;
        InvalidateVisual();
    }

    protected override void OnPointerMoved(PointerEventArgs e)
    {
        base.OnPointerMoved(e);
        Hover(MarkerAt(e.GetPosition(this)));
    }

    protected override void OnPointerExited(PointerEventArgs e)
    {
        base.OnPointerExited(e);
        Hover(-1);
    }

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    {
        base.OnPointerPressed(e);
        if (!e.GetCurrentPoint(this).Properties.IsLeftButtonPressed)
        {
            _view?.PressFrom(e);
            return;
        }
        _pressed = MarkerAt(e.GetPosition(this));
        e.Pointer.Capture(this);
        e.Handled = true;
    }

    protected override void OnPointerReleased(PointerReleasedEventArgs e)
    {
        base.OnPointerReleased(e);
        if (_pressed < 0 || e.InitialPressMouseButton != MouseButton.Left) return;
        int marker = MarkerAt(e.GetPosition(this)) == _pressed ? _pressed : -1;
        _pressed = -1;
        e.Pointer.Capture(null);
        e.Handled = true;
        if (marker < 0) return;
        Hover(-1);
        _view?.Enter(_places[marker].Place);
    }

    protected override void OnPointerCaptureLost(PointerCaptureLostEventArgs e)
    {
        base.OnPointerCaptureLost(e);
        _pressed = -1;
    }

    protected override void OnPointerWheelChanged(PointerWheelEventArgs e)
    {
        base.OnPointerWheelChanged(e);
        _view?.WheelFrom(e);
        e.Handled = true;
    }
}

using System.Globalization;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;
using PointPrep.Core.Geometry;

namespace PointPrep.Viewer;

/// <param name="Text">Empty for a line without a label.</param>
public sealed record MeasureMark(Vec3 From, Vec3 To, string Text)
{
    /// <summary>A thin dashed line from here to <see cref="From"/>: the measured surface goes on to there.</summary>
    public Vec3? Extension { get; init; }
    /// <summary>Direction of the measured surfaces; zero when there are none.</summary>
    public Vec3 Normal { get; init; }
}

/// <summary>Dimension lines with their texts, drawn over the point cloud view: OpenGL has no fonts. Takes no input.</summary>
public sealed class MeasureOverlay : Control
{
    private const double Tick = 7, PatchSize = 0.1;
    private static readonly IBrush Yellow = new SolidColorBrush(Color.FromRgb(255, 214, 64)), Plate = new SolidColorBrush(Color.FromArgb(215, 16, 18, 22));
    private static readonly IPen Shadow = new Pen(new SolidColorBrush(Color.FromArgb(170, 0, 0, 0)), 4), Line = new Pen(Yellow, 2),
                                 Dashed = new Pen(Yellow, 2, new DashStyle([4, 3], 0)),
                                 Thin = new Pen(Yellow, 1.5, new DashStyle([6, 5], 0)), Outline = new Pen(Yellow, 1.5);
    private static readonly IBrush Tint = new SolidColorBrush(Color.FromArgb(50, 255, 214, 64));

    public MeasureOverlay() => (IsHitTestVisible, ClipToBounds) = (false, true);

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

    private IReadOnlyList<MeasureMark> _marks = [];
    public IReadOnlyList<MeasureMark> Marks { get => _marks; set { _marks = value; InvalidateVisual(); } }

    private MeasureMark? _preview;
    /// <summary>What the next click would give.</summary>
    public MeasureMark? Preview { get => _preview; set { _preview = value; InvalidateVisual(); } }

    private Vec3? _start;
    /// <summary>The first of two clicked places.</summary>
    public Vec3? Start { get => _start; set { _start = value; InvalidateVisual(); } }

    public override void Render(DrawingContext context)
    {
        if (_view == null) return;
        foreach (var m in _marks) Draw(context, m, Line);
        if (_preview is { } p)
        {
            // What the result rests on: a piece of both surfaces.
            Patch(context, p.Extension ?? p.From, p.Normal);
            Patch(context, p.To, p.Normal);
            Draw(context, p, Dashed);
        }
        if (_start is { } s && _view.Segment(s, s) is { } at) context.DrawEllipse(Yellow, new Pen(Brushes.Black), at.From, 5, 5);
    }

    /// <summary>A square on a surface, upright when the surface is.</summary>
    private void Patch(DrawingContext context, Vec3 center, Vec3 normal)
    {
        if (normal == Vec3.Zero) return;
        var u = Vec3.Unit(Math.Abs(normal.Z) < 0.9 ? 2 : 0).Cross(normal).Normalized() * PatchSize;
        var v = normal.Cross(u);
        var corners = new Point[4];
        Vec3[] places = [center - u - v, center + u - v, center + u + v, center - u + v];
        for (int i = 0; i < 4; i++)
        {
            if (_view!.Segment(places[i], places[i]) is not { } s) return;
            corners[i] = s.From;
        }
        context.DrawGeometry(Tint, Outline, new PolylineGeometry([.. corners, corners[0]], true));
    }

    private void Draw(DrawingContext context, MeasureMark mark, IPen pen)
    {
        if (_view!.Segment(mark.From, mark.To) is not { } s) return;
        if (mark.Extension is { } e && _view.Segment(e, mark.From) is { } x)
        {
            context.DrawLine(Shadow, x.From, x.To);
            context.DrawLine(Thin, x.From, x.To);
            context.DrawEllipse(Yellow, new Pen(Brushes.Black), x.From, 3.5, 3.5);
        }
        var along = new Vector(s.To.X - s.From.X, s.To.Y - s.From.Y);
        var across = along.Length > 1 ? new Vector(-along.Y, along.X) / along.Length * Tick : new Vector(0, Tick);
        foreach (var p in (IPen[])[Shadow, pen])
        {
            context.DrawLine(p, s.From, s.To);
            context.DrawLine(p, s.From - across, s.From + across);
            context.DrawLine(p, s.To - across, s.To + across);
        }
        if (mark.Text.Length == 0) return;
        var text = new FormattedText(mark.Text, CultureInfo.CurrentCulture, FlowDirection.LeftToRight, new Typeface(FontFamily.Default, weight: FontWeight.SemiBold), 14, Yellow);
        // In the middle of the part that is on the screen, so a long measurement seen from near also shows its value.
        var (a, b) = OnScreen(s.From, s.To);
        var middle = new Point((a.X + b.X) / 2, (a.Y + b.Y) / 2);
        // Beside a line that is too short to hold the text.
        if (along.Length < text.Width + 30) middle += new Vector(0, -text.Height - 6);
        var plate = new Rect(middle.X - text.Width / 2 - 6, middle.Y - text.Height / 2 - 2, text.Width + 12, text.Height + 4);
        context.DrawRectangle(Plate, null, plate, 4, 4);
        context.DrawText(text, new(plate.X + 6, plate.Y + 2));
    }

    private (Point, Point) OnScreen(Point a, Point b)
    {
        double from = 0, to = 1;
        foreach (var (start, change, size) in new[] { (a.X, b.X - a.X, Bounds.Width), (a.Y, b.Y - a.Y, Bounds.Height) })
        {
            if (Math.Abs(change) < 1e-9) continue;
            double t0 = -start / change, t1 = (size - start) / change;
            (from, to) = (Math.Max(from, Math.Min(t0, t1)), Math.Min(to, Math.Max(t0, t1)));
        }
        return from < to ? (a + (b - a) * from, a + (b - a) * to) : (a, b);
    }
}

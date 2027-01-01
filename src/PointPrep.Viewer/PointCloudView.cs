using System.Numerics;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.OpenGL;
using Avalonia.OpenGL.Controls;
using Avalonia.Rendering;
using Avalonia.Threading;
using PointPrep.Core;
using PointPrep.Core.Geometry;
using static Avalonia.OpenGL.GlConsts;

namespace PointPrep.Viewer;

/// <summary>
/// Point cloud view: left drag orbits, right or middle drag pans, the wheel zooms. A crop box hides the points outside it in
/// the vertex shader, so dragging a grip is immediate however large the cloud is.
/// </summary>
public sealed partial class PointCloudView : OpenGlControlBase, ICustomHitTest
{
    private const double GripSize = 11, GripHit = 13, DragThreshold = 4;
    internal static readonly Vector3[] AxisColors = [new(1, 0.4f, 0.35f), new(0.2f, 0.85f, 0.54f), new(0.43f, 0.66f, 1)];
    private static readonly Vector3 MoveColor = new(0.95f, 0.95f, 0.95f), HoverColor = new(1, 0.88f, 0.35f), HotColor = new(1, 0.55f, 0.1f);

    // Missing from Avalonia's GlConsts.
    private const int GL_POINTS = 0, GL_LINES = 1, GL_BLEND = 0x0BE2, GL_SRC_ALPHA = 0x0302, GL_ONE_MINUS_SRC_ALPHA = 0x0303;
    private static readonly Cursor GripCursor = new(StandardCursorType.Hand), PickCursor = new(StandardCursorType.Cross);

    private readonly OrbitCamera _camera = new();
    private PointCloud? _cloud;
    private Box3 _bounds;
    private bool _fitPending;

    public PointCloudView()
    {
        Focusable = true; // a click ends the editing of a text field
        LostFocus += (_, _) => StopWalking(); // the keys belong to something else now
    }

    // OpenGlControlBase draws nothing that Avalonia could hit, so without this the mouse goes through the view.
    bool ICustomHitTest.HitTest(Point point) => new Rect(Bounds.Size).Contains(point);

    // ---------------- Interface ----------------

    /// <summary>The box changed by its grips; true when the change is finished.</summary>
    public event Action<Box3, bool>? CropDragged;

    /// <summary>A point was clicked while <see cref="Picking"/>: its index in the cloud.</summary>
    public event Action<int>? PointPicked;

    /// <summary>The point under the mouse changed while <see cref="Picking"/>; -1 = none.</summary>
    public event Action<int>? PointHovered;

    /// <summary>The camera or the size of the view changed: things drawn over the view must follow.</summary>
    public event Action? ViewMoved;
    private Matrix4x4 _shownMatrix;

    /// <summary>How the scene is turned on the screen, see <see cref="OrbitCamera.Rotation"/>.</summary>
    public Matrix4x4 Rotation => _camera.Rotation;

    /// <summary>A line of the scene on the screen; null when it is behind the camera.</summary>
    public (Point From, Point To)? Segment(Vec3 a, Vec3 b) => Bounds.Width >= 1 && Bounds.Height >= 1 && _camera.Project(a, b, Bounds.Width, Bounds.Height) is { } s
        ? (new(s.From.X, s.From.Y), new(s.To.X, s.To.Y)) : null;

    /// <param name="keepView">Look at the same place as before instead of the whole cloud.</param>
    /// <param name="colors">RGBA, 4 bytes per point.</param>
    public void SetCloud(PointCloud cloud, byte[] colors, bool keepView = false)
    {
        SetColors(colors, cloud.Count);
        SetPositions(cloud);
        if (keepView) RequestNextFrameRendering();
        else Fit();
    }

    /// <summary>The same points in the same order, moved by <paramref name="change"/>. The view keeps its place in the scene.</summary>
    public void MoveCloud(PointCloud cloud, RigidTransform change)
    {
        if (cloud.Count != _cloud?.Count) throw new ArgumentException("Not the same points.");
        SetPositions(cloud);
        _camera.Follow(change);
        RequestNextFrameRendering();
    }

    private void SetPositions(PointCloud cloud)
    {
        _cloud = cloud;
        _bounds = cloud.TypicalBounds();
        _camera.SceneRadius = Math.Max(0.1f, (float)cloud.Bounds().Size.Length);
        (_grid, _gridDirty) = (FloorGrid.Build(cloud, _bounds), true);
        (_positionsDirty, _drag, _hoverGrip, _hoverPoint) = (true, null, -1, -1);
    }

    private bool _picking;
    /// <summary>A click picks a point instead of a grip of the crop box; the point under the mouse is marked.</summary>
    public bool Picking
    {
        get => _picking;
        set
        {
            if (_picking == value) return;
            (_picking, _hoverPoint, _hoverGrip) = (value, -1, -1);
            CancelDrag();
            Cursor = value ? PickCursor : null;
            RequestNextFrameRendering();
        }
    }

    public void SetColors(byte[] colors) => SetColors(colors, _cloud?.Count ?? 0);

    private void SetColors(byte[] colors, int count)
    {
        if (colors.Length != 4 * count) throw new ArgumentException("Four bytes per point are needed.");
        (_colors, _colorsDirty) = (colors, true);
        RequestNextFrameRendering();
    }

    private Box3? _crop;
    /// <summary>Points outside are hidden; null = everything is shown.</summary>
    public Box3? Crop
    {
        get => _crop;
        set { _crop = value; if (value == null) _drag = null; RequestNextFrameRendering(); }
    }

    private bool _cropEditable;
    /// <summary>Shows the box and its grips.</summary>
    public bool CropEditable
    {
        get => _cropEditable;
        set { _cropEditable = value; if (!value) CancelDrag(); RequestNextFrameRendering(); }
    }

    private bool _showGrid = true;
    /// <summary>The grid on the floor.</summary>
    public bool ShowGrid
    {
        get => _showGrid;
        set { _showGrid = value; RequestNextFrameRendering(); }
    }

    private double _pointSize = 2;
    public double PointSize
    {
        get => _pointSize;
        set { _pointSize = value; RequestNextFrameRendering(); }
    }

    /// <summary>Has no effect inside the cloud, where the view is always in perspective.</summary>
    public bool Orthographic
    {
        get => _camera.Orthographic;
        set { _camera.Orthographic = value; RequestNextFrameRendering(); }
    }

    /// <summary>Looks from the given direction; target and zoom stay. A grip that follows the mouse is let go: it would jump.</summary>
    public void LookFrom(Vec3 towardViewer)
    {
        CancelDrag();
        _camera.LookFrom(towardViewer);
        RequestNextFrameRendering();
    }

    /// <summary>Fits the visible part, that is the crop box or the whole cloud, seen from outside.</summary>
    public void Fit()
    {
        Leave();
        // The size is not known before the first layout: the first frame does it then.
        _fitPending = Bounds.Width < 1 || Bounds.Height < 1;
        if (!_fitPending) _camera.Fit(_crop ?? _bounds, Bounds.Width, Bounds.Height);
        RefreshHover();
        RequestNextFrameRendering();
    }

    /// <summary>Returns the box to where it was before the grip was taken. False when no grip is held.</summary>
    public bool CancelDrag()
    {
        if (_drag == null) return false;
        (_drag, var before) = (null, _beforeDrag);
        Crop = before;
        CropDragged?.Invoke(before, true);
        return true;
    }

    // ---------------- Mouse ----------------

    private Point _down, _last;
    private bool _orbiting;
    private BoxDrag? _drag;
    private Box3 _beforeDrag;
    private bool _gripReleased; // clicked instead of dragged: the grip follows the mouse until the next click
    private int _hoverGrip = -1;

    private ViewRay RayAt(Point p) => _camera.Ray(p.X, p.Y, Bounds.Width, Bounds.Height);

    private int GripAt(Point p)
    {
        if (!_cropEditable || _picking || _crop is not { } box) return -1;
        var (best, distance) = (-1, GripHit);
        for (int i = 0; i <= BoxDrag.MoveGrip; i++)
            if (_camera.Project(BoxDrag.GripPosition(box, i), Bounds.Width, Bounds.Height) is { } s
                && Point.Distance(new(s.X, s.Y), p) is var d && d < distance)
                (best, distance) = (i, d);
        return best;
    }

    protected override void OnPointerPressed(PointerPressedEventArgs e)
    {
        base.OnPointerPressed(e);
        Focus();
        var point = e.GetCurrentPoint(this);
        _down = _last = point.Position;
        _orbiting = false;
        e.Pointer.Capture(this);
        if (_drag != null)
        {
            if (point.Properties.IsRightButtonPressed) CancelDrag();
            return;
        }
        if (point.Properties.IsLeftButtonPressed && GripAt(_down) is >= 0 and var grip)
        {
            _beforeDrag = _crop!.Value;
            _drag = new BoxDrag(_beforeDrag, grip, RayAt(_down), new(_camera.Forward.X, _camera.Forward.Y, _camera.Forward.Z));
            _gripReleased = false;
            StopWalking(); // the grip follows the mouse from here
            RequestNextFrameRendering();
        }
    }

    protected override void OnPointerMoved(PointerEventArgs e)
    {
        base.OnPointerMoved(e);
        var p = e.GetPosition(this);
        var buttons = e.GetCurrentPoint(this).Properties;
        var (dx, dy) = (p.X - _last.X, p.Y - _last.Y);
        _last = p;
        if (_drag != null && !buttons.IsMiddleButtonPressed)
        {
            _drag.MoveTo(RayAt(p));
            Crop = _drag.Box;
            CropDragged?.Invoke(_drag.Box, false);
        }
        else if (e.Pointer.Captured == this && (buttons.IsLeftButtonPressed || buttons.IsRightButtonPressed || buttons.IsMiddleButtonPressed))
        {
            if (!_orbiting && Point.Distance(p, _down) <= DragThreshold) return;
            if (!_orbiting) ClearHover();
            _orbiting = true;
            if (buttons.IsLeftButtonPressed && Inside) _camera.Look(dx, dy, Bounds.Height);
            else if (buttons.IsLeftButtonPressed) _camera.Orbit(dx, dy);
            else _camera.Pan(dx, dy, Bounds.Height);
            RequestNextFrameRendering();
        }
        else if (_picking) HoverPoint(p);
        else if (GripAt(p) is var grip && grip != _hoverGrip)
        {
            _hoverGrip = grip;
            Cursor = grip >= 0 ? GripCursor : null;
            RequestNextFrameRendering();
        }
    }

    protected override void OnPointerReleased(PointerReleasedEventArgs e)
    {
        base.OnPointerReleased(e);
        if (e.Pointer.Captured != this) return; // pressed somewhere else
        e.Pointer.Capture(null);
        if (_orbiting) RefreshHover();
        if (_picking && !_orbiting && e.InitialPressMouseButton == MouseButton.Left && _cloud is { } cloud)
        {
            var p = e.GetPosition(this);
            if (PointPicker.Pick(cloud, _camera.ViewProjection(Bounds.Width, Bounds.Height), Bounds.Width, Bounds.Height, p.X, p.Y, _crop, _pointSize, PointGrowth, LargestPoint) is >= 0 and var i)
                PointPicked?.Invoke(i);
            return;
        }
        if (_drag == null || e.InitialPressMouseButton != MouseButton.Left) return;
        if (!_gripReleased && Point.Distance(e.GetPosition(this), _down) <= DragThreshold)
        {
            _gripReleased = true;
            return;
        }
        var box = _drag.Box;
        _drag = null;
        CropDragged?.Invoke(box, true);
        RequestNextFrameRendering();
    }

    protected override void OnPointerWheelChanged(PointerWheelEventArgs e)
    {
        base.OnPointerWheelChanged(e);
        if (Inside) _camera.Approach(WheelStep * e.Delta.Y);
        else _camera.Zoom(e.Delta.Y);
        e.Handled = true;
        RefreshHover();
        RequestNextFrameRendering();
    }

    /// <summary>For a control over the view: the mouse works there as it does here.</summary>
    internal void PressFrom(PointerPressedEventArgs e) => OnPointerPressed(e);
    internal void WheelFrom(PointerWheelEventArgs e) => OnPointerWheelChanged(e);

    protected override void OnPointerExited(PointerEventArgs e)
    {
        base.OnPointerExited(e);
        ClearHover();
    }

    /// <summary>The view has changed under a mouse that stays where it is.</summary>
    private void RefreshHover()
    {
        ClearHover();
        if (_picking && IsPointerOver) HoverPoint(_last);
    }

    private void ClearHover()
    {
        _hoverRequest = null;
        _hoverVersion++;
        if (_hoverPoint < 0) return;
        _hoverPoint = -1;
        PointHovered?.Invoke(-1);
        RequestNextFrameRendering();
    }

    private int _hoverPoint = -1, _hoverVersion;
    private Point? _hoverRequest;
    private bool _hoverBusy;

    /// <summary>In the background and always from the latest position, so a large cloud does not slow the mouse down.</summary>
    private async void HoverPoint(Point p)
    {
        _hoverRequest = p;
        if (_hoverBusy) return;
        _hoverBusy = true;
        while (_hoverRequest is { } at && _picking && _cloud is { } cloud)
        {
            _hoverRequest = null;
            int version = _hoverVersion;
            var (matrix, w, h, crop, size, growth) = (_camera.ViewProjection(Bounds.Width, Bounds.Height), Bounds.Width, Bounds.Height, _crop, _pointSize, PointGrowth);
            int i = await Task.Run(() => PointPicker.Pick(cloud, matrix, w, h, at.X, at.Y, crop, size, growth, LargestPoint));
            if (!_picking || cloud != _cloud || version != _hoverVersion || i == _hoverPoint) continue;
            _hoverPoint = i;
            PointHovered?.Invoke(i);
            RequestNextFrameRendering();
        }
        _hoverBusy = false;
    }

    // ---------------- OpenGL ----------------

    private byte[]? _colors;
    private float[] _grid = FloorGrid.Build(null, default);
    private bool _positionsDirty, _colorsDirty, _gridDirty;
    private int _program, _positionBuffer, _colorBuffer, _gridBuffer, _overlayBuffer, _vertexArray, _pointCount;
    private int _uMatrix, _uSize, _uGrowth, _uLargest, _uAlpha, _uClip, _uClipMin, _uClipMax;
    // Not in Avalonia's GlInterface.
    private unsafe delegate* unmanaged[Stdcall]<int, int, int, void> _drawArrays;
    private unsafe delegate* unmanaged[Stdcall]<int, int, void> _blendFunc;
    private unsafe delegate* unmanaged[Stdcall]<int, void> _disable;
    private unsafe delegate* unmanaged[Stdcall]<int, float, float, float, void> _uniform3;

    private const string VertexShader = """
        ATTRIBUTE vec3 aPosition;
        ATTRIBUTE vec3 aColor;
        uniform mat4 uMatrix;
        uniform float uSize;
        uniform float uGrowth;
        uniform float uLargest;
        uniform float uClip;
        uniform vec3 uClipMin;
        uniform vec3 uClipMax;
        VARYING vec3 vColor;
        void main() {
            gl_Position = uMatrix * vec4(aPosition, 1.0);
            gl_PointSize = max(uSize, min(uGrowth / max(gl_Position.w, 0.001), uLargest));
            vColor = aColor;
            // Outside the box: beyond the far plane, so the point is clipped away.
            if (uClip > 0.5 && (any(lessThan(aPosition, uClipMin)) || any(greaterThan(aPosition, uClipMax))))
                gl_Position = vec4(0.0, 0.0, 2.0, 1.0);
        }

        """;

    private const string FragmentShader = """
        VARYING vec3 vColor;
        uniform float uAlpha;
        void main() { FRAG_COLOR = vec4(vColor, uAlpha); }

        """;

    /// <summary>GLSL 100 (ES: ANGLE, the default on Windows), 150 (desktop OpenGL 3.2+) or 120.</summary>
    private string Header(bool fragment)
    {
        bool es = GlVersion.Type == GlProfileType.OpenGLES;
        bool modern = !es && (GlVersion.Major > 3 || GlVersion is { Major: 3, Minor: >= 2 });
        string version = es ? "#version 100\nprecision highp float;\n" : modern ? "#version 150\n" : "#version 120\n";
        return version + (modern, fragment) switch
        {
            (true, true) => "#define VARYING in\nout vec4 fragColor;\n#define FRAG_COLOR fragColor\n#define TEXTURE texture\n",
            (true, false) => "#define ATTRIBUTE in\n#define VARYING out\n",
            (false, true) => "#define VARYING varying\n#define FRAG_COLOR gl_FragColor\n#define TEXTURE texture2D\n",
            _ => "#define ATTRIBUTE attribute\n#define VARYING varying\n",
        };
    }

    protected override unsafe void OnOpenGlInit(GlInterface gl)
    {
        _drawArrays = (delegate* unmanaged[Stdcall]<int, int, int, void>)gl.GetProcAddress("glDrawArrays");
        _blendFunc = (delegate* unmanaged[Stdcall]<int, int, void>)gl.GetProcAddress("glBlendFunc");
        _disable = (delegate* unmanaged[Stdcall]<int, void>)gl.GetProcAddress("glDisable");
        _uniform3 = (delegate* unmanaged[Stdcall]<int, float, float, float, void>)gl.GetProcAddress("glUniform3f");

        _program = CreateProgram(gl, FragmentShader);
        _uMatrix = gl.GetUniformLocationString(_program, "uMatrix");
        _uSize = gl.GetUniformLocationString(_program, "uSize");
        _uGrowth = gl.GetUniformLocationString(_program, "uGrowth");
        _uLargest = gl.GetUniformLocationString(_program, "uLargest");
        _uAlpha = gl.GetUniformLocationString(_program, "uAlpha");
        _uClip = gl.GetUniformLocationString(_program, "uClip");
        _uClipMin = gl.GetUniformLocationString(_program, "uClipMin");
        _uClipMax = gl.GetUniformLocationString(_program, "uClipMax");

        (_positionBuffer, _colorBuffer, _gridBuffer, _overlayBuffer) = (gl.GenBuffer(), gl.GenBuffer(), gl.GenBuffer(), gl.GenBuffer());
        _vertexArray = gl.GenVertexArray();
        (_positionsDirty, _colorsDirty, _gridDirty) = (_cloud != null, _colors != null, true); // a new context starts empty
        if (GlVersion.Type == GlProfileType.OpenGL) gl.Enable(0x8642); // GL_PROGRAM_POINT_SIZE
        InitPhoto(gl);
    }

    private int CreateProgram(GlInterface gl, string fragmentShader)
    {
        int vertex = gl.CreateShader(GL_VERTEX_SHADER), fragment = gl.CreateShader(GL_FRAGMENT_SHADER), program = gl.CreateProgram();
        Check(gl.CompileShaderAndGetError(vertex, Header(false) + VertexShader));
        Check(gl.CompileShaderAndGetError(fragment, Header(true) + fragmentShader));
        gl.AttachShader(program, vertex);
        gl.AttachShader(program, fragment);
        gl.BindAttribLocationString(program, 0, "aPosition");
        gl.BindAttribLocationString(program, 1, "aColor");
        Check(gl.LinkProgramAndGetError(program));
        gl.DeleteShader(vertex);
        gl.DeleteShader(fragment);
        return program;

        static void Check(string? error)
        {
            if (!string.IsNullOrEmpty(error)) throw new InvalidOperationException("OpenGL shader: " + error);
        }
    }

    protected override void OnOpenGlDeinit(GlInterface gl)
    {
        foreach (int buffer in new[] { _positionBuffer, _colorBuffer, _gridBuffer, _overlayBuffer }) gl.DeleteBuffer(buffer);
        gl.DeleteVertexArray(_vertexArray);
        gl.DeleteProgram(_program);
        DeinitPhoto(gl);
        _pointCount = 0;
    }

    protected override unsafe void OnOpenGlRender(GlInterface gl, int fb)
    {
        if (_fitPending) Fit();
        double scaling = TopLevel.GetTopLevel(this)?.RenderScaling ?? 1;
        gl.Viewport(0, 0, (int)(Bounds.Width * scaling), (int)(Bounds.Height * scaling));
        gl.ClearColor(42 / 255f, 42 / 255f, 42 / 255f, 1); // the same grey as the panels around the view
        gl.Clear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        gl.BindVertexArray(_vertexArray);
        if (_positionsDirty && _cloud != null)
        {
            fixed (float* p = _cloud.Xyz) Upload(gl, _positionBuffer, p, _cloud.Xyz.Length * sizeof(float));
            (_positionsDirty, _pointCount) = (false, _cloud.Count);
        }
        if (_colorsDirty && _colors != null)
        {
            fixed (byte* p = _colors) Upload(gl, _colorBuffer, p, _colors.Length);
            _colorsDirty = false;
        }
        if (_gridDirty)
        {
            fixed (float* p = _grid) Upload(gl, _gridBuffer, p, _grid.Length * sizeof(float));
            _gridDirty = false;
        }

        var matrix = _camera.ViewProjection(Bounds.Width, Bounds.Height);
        if (matrix != _shownMatrix)
        {
            _shownMatrix = matrix;
            Dispatcher.UIThread.Post(() => ViewMoved?.Invoke()); // not in the middle of drawing
        }
        gl.UseProgram(_program);
        gl.UniformMatrix4fv(_uMatrix, 1, false, &matrix);
        gl.Uniform1f(_uAlpha, 1);
        gl.EnableVertexAttribArray(0);
        gl.EnableVertexAttribArray(1);
        if (_showGrid)
        {
            // First and without depth: everything else is drawn over it, also the points of the floor itself.
            _disable(GL_DEPTH_TEST);
            gl.Uniform1f(_uClip, 0);
            gl.BindBuffer(GL_ARRAY_BUFFER, _gridBuffer);
            DrawBuffer(gl, GL_LINES, 0, _grid.Length / 6);
        }
        if (_pointCount == 0) return;

        gl.Uniform1f(_uSize, (float)(_pointSize * scaling));
        gl.Uniform1f(_uGrowth, (float)(PointGrowth * scaling));
        gl.Uniform1f(_uLargest, (float)(LargestPoint * scaling));
        gl.Uniform1f(_uClip, _crop != null ? 1 : 0);
        if (_crop is { } c)
        {
            _uniform3(_uClipMin, (float)c.Min.X, (float)c.Min.Y, (float)c.Min.Z);
            _uniform3(_uClipMax, (float)c.Max.X, (float)c.Max.Y, (float)c.Max.Z);
        }
        gl.Enable(GL_DEPTH_TEST);
        gl.BindBuffer(GL_ARRAY_BUFFER, _positionBuffer);
        gl.VertexAttribPointer(0, 3, GL_FLOAT, 0, 3 * sizeof(float), IntPtr.Zero);
        gl.BindBuffer(GL_ARRAY_BUFFER, _colorBuffer);
        gl.VertexAttribPointer(1, 4, GL_UNSIGNED_BYTE, 1, 4, IntPtr.Zero);
        _drawArrays(GL_POINTS, 0, _pointCount);
        DrawPhoto(gl);

        gl.UseProgram(_program);
        gl.Uniform1f(_uClip, 0);
        gl.Uniform1f(_uGrowth, 0);
        BeginOverlay(gl);
        // The origin is often at a scanner: there the arrows would be in the eye of the viewer.
        if (!Inside || Eye.Length > 0.5) DrawAxes(gl);
        if (_cropEditable && !_picking && _crop is { } box) DrawBox(gl, box, scaling);
        if (_picking && _hoverPoint >= 0 && _cloud is { } cloud) DrawSquares(gl, [(cloud[_hoverPoint], HoverColor)], scaling);
        _disable(GL_BLEND);
    }

    /// <summary>Always on top: boxes and marks are also seen through the points.</summary>
    private unsafe void BeginOverlay(GlInterface gl)
    {
        _disable(GL_DEPTH_TEST);
        gl.Enable(GL_BLEND);
        _blendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        gl.Uniform1f(_uAlpha, 1);
    }

    /// <summary>X red, Y green, Z blue from the origin; always the same size on the screen.</summary>
    private void DrawAxes(GlInterface gl)
    {
        var lines = new List<float>();
        double length = 0.12 * _camera.Distance;
        for (int axis = 0; axis < 3; axis++)
        {
            var tip = Vec3.Unit(axis) * length;
            var side = Vec3.Unit((axis + 1) % 3) * (0.06 * length);
            Add(lines, Vec3.Zero, AxisColors[axis]);
            Add(lines, tip, AxisColors[axis]);
            foreach (var s in (Vec3[])[side, -side])
            {
                Add(lines, tip, AxisColors[axis]);
                Add(lines, tip * 0.85 + s, AxisColors[axis]);
            }
        }
        Draw(gl, lines, GL_LINES, 0, lines.Count / 6);
    }

    private void DrawBox(GlInterface gl, Box3 box, double scaling)
    {
        var faces = new List<float>();
        var lines = new List<float>();
        foreach (int[] f in (int[][])[[0, 2, 6, 4], [1, 3, 7, 5], [0, 1, 5, 4], [2, 3, 7, 6], [0, 1, 3, 2], [4, 5, 7, 6]])
            foreach (int k in (int[])[0, 1, 2, 0, 2, 3])
                Add(faces, box.Corner(f[k]), new(0.45f, 0.75f, 1));
        for (int e = 0; e < Box3.Edges.Length; e++)
        {
            Add(lines, box.Corner(Box3.Edges[e].A), AxisColors[e / 4]);
            Add(lines, box.Corner(Box3.Edges[e].B), AxisColors[e / 4]);
        }
        gl.Uniform1f(_uAlpha, 0.06f);
        Draw(gl, faces, GL_TRIANGLES, 0, faces.Count / 6);
        gl.Uniform1f(_uAlpha, 1);
        Draw(gl, lines, GL_LINES, 0, lines.Count / 6);
        DrawSquares(gl, Enumerable.Range(0, BoxDrag.MoveGrip + 1).Select(i => (BoxDrag.GripPosition(box, i),
            i == _drag?.Grip ? HotColor : _drag == null && i == _hoverGrip ? HoverColor : i == BoxDrag.MoveGrip ? MoveColor : AxisColors[i / 2])).ToList(), scaling);
    }

    /// <summary>Black squares first, then smaller coloured ones: visible on any background.</summary>
    private void DrawSquares(GlInterface gl, IReadOnlyList<(Vec3 Position, Vector3 Color)> squares, double scaling)
    {
        var data = new List<float>();
        foreach (var s in squares) Add(data, s.Position, Vector3.Zero);
        foreach (var s in squares) Add(data, s.Position, s.Color);
        gl.Uniform1f(_uSize, (float)((GripSize + 3) * scaling));
        Draw(gl, data, GL_POINTS, 0, squares.Count);
        gl.Uniform1f(_uSize, (float)(GripSize * scaling));
        Draw(gl, data, GL_POINTS, squares.Count, squares.Count);
    }

    private static void Add(List<float> list, Vec3 p, Vector3 c) =>
        list.AddRange([(float)p.X, (float)p.Y, (float)p.Z, c.X, c.Y, c.Z]);

    private unsafe void Draw(GlInterface gl, List<float> data, int mode, int first, int count)
    {
        fixed (float* p = data.ToArray()) Upload(gl, _overlayBuffer, p, data.Count * sizeof(float));
        DrawBuffer(gl, mode, first, count);
    }

    /// <summary>The bound buffer: position and colour, 6 floats per vertex.</summary>
    private unsafe void DrawBuffer(GlInterface gl, int mode, int first, int count)
    {
        gl.VertexAttribPointer(0, 3, GL_FLOAT, 0, 6 * sizeof(float), IntPtr.Zero);
        gl.VertexAttribPointer(1, 3, GL_FLOAT, 0, 6 * sizeof(float), 3 * sizeof(float));
        _drawArrays(mode, first, count);
    }

    private static unsafe void Upload(GlInterface gl, int buffer, void* data, int bytes)
    {
        gl.BindBuffer(GL_ARRAY_BUFFER, buffer);
        gl.BufferData(GL_ARRAY_BUFFER, bytes, (IntPtr)data, GL_STATIC_DRAW);
    }
}

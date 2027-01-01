using System.Numerics;
using Avalonia.OpenGL;
using Avalonia.Threading;
using static Avalonia.OpenGL.GlConsts;

namespace PointPrep.Viewer;

/// <summary>
/// The photo around a scanner in place of the points. It is right only from where it was taken, so it is shown while the
/// viewer stands there, and never with a crop box, which a photo cannot follow. The points stay under it: they are what a
/// click picks, and they are seen where there is no photo.
/// </summary>
public sealed partial class PointCloudView
{
    private const double SamePlace = 0.01; // metres

    private IReadOnlyList<Panorama> _panoramas = [];
    public IReadOnlyList<Panorama> Panoramas
    {
        get => _panoramas;
        set { _panoramas = value; RequestNextFrameRendering(); }
    }

    private bool _showPhoto = true;
    public bool ShowPhoto
    {
        get => _showPhoto;
        set { _showPhoto = value; RequestNextFrameRendering(); }
    }

    /// <summary>The photo that can be shown from where the viewer is now.</summary>
    public Panorama? PhotoHere => Inside && _crop == null ? _panoramas.FirstOrDefault(p => (p.Pose.T - Eye).Length < SamePlace) : null;

    /// <summary><see cref="PhotoHere"/> came or went.</summary>
    public event Action? PhotoHereChanged;
    private bool _hadPhoto;

    private (byte[] Jpeg, byte[] Rgba, int Width, int Height)? _decoded; // waits for the next frame
    private byte[]? _textureOf, _failed;
    private bool _decoding;
    private int _photoProgram, _texture, _largestTexture;

    private const string PhotoShader = """
        VARYING vec3 vColor; // direction
        uniform sampler2D uPhoto;
        void main() {
            vec4 color = TEXTURE(uPhoto, vec2(0.5 - atan(vColor.y, vColor.x) / 6.28318531, 0.5 - atan(vColor.z, length(vColor.xy)) / 3.14159265));
            if (color.a < 0.5) discard;
            FRAG_COLOR = vec4(color.rgb, 1.0);
        }

        """;

    private unsafe void InitPhoto(GlInterface gl)
    {
        _photoProgram = CreateProgram(gl, PhotoShader);
        // The corners are given on the screen; the other uniforms stay zero, which also means texture unit 0.
        gl.UseProgram(_photoProgram);
        var identity = Matrix4x4.Identity;
        gl.UniformMatrix4fv(gl.GetUniformLocationString(_photoProgram, "uMatrix"), 1, false, &identity);
        gl.GetIntegerv(0x0D33, out _largestTexture); // GL_MAX_TEXTURE_SIZE
        _texture = gl.GenTexture();
        _textureOf = null;
    }

    private void DeinitPhoto(GlInterface gl)
    {
        gl.DeleteTexture(_texture);
        gl.DeleteProgram(_photoProgram);
        _textureOf = null;
    }

    /// <summary>Over the points, without depth. Leaves its own program in use.</summary>
    private unsafe void DrawPhoto(GlInterface gl)
    {
        var photo = PhotoHere;
        if (photo != null != _hadPhoto)
        {
            _hadPhoto = !_hadPhoto;
            Dispatcher.UIThread.Post(() => PhotoHereChanged?.Invoke()); // not in the middle of drawing
        }
        if (_textureOf != null && _panoramas.All(p => p.Jpeg != _textureOf))
        {
            // Another scan: the old photo is over a hundred megabytes.
            gl.DeleteTexture(_texture);
            (_texture, _textureOf) = (gl.GenTexture(), null);
        }
        // The viewer has gone elsewhere, or the graphics card has changed meanwhile.
        if (_decoded is { } d && (d.Jpeg != photo?.Jpeg || d.Width > _largestTexture)) _decoded = null;
        if (photo == null || !_showPhoto) return;

        gl.ActiveTexture(GL_TEXTURE0);
        gl.BindTexture(GL_TEXTURE_2D, _texture);
        if (_decoded is { } image)
        {
            // Sideways the texture repeats, which is the default: no seam behind the scanner.
            gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            while (gl.GetError() != 0) { } // of something earlier
            fixed (byte* p = image.Rgba) gl.TexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, image.Width, image.Height, 0, GL_RGBA, GL_UNSIGNED_BYTE, (IntPtr)p);
            _decoded = null;
            if (gl.GetError() == 0) _textureOf = image.Jpeg;
            else (_textureOf, _failed) = (null, image.Jpeg);
        }
        if (photo.Jpeg == _textureOf)
        {
            _disable(GL_DEPTH_TEST);
            gl.UseProgram(_photoProgram);
            Draw(gl, [.. Panorama.Triangle(_camera, Bounds.Width, Bounds.Height, photo.Pose)], GL_TRIANGLES, 0, 3);
        }
        else if (photo.Jpeg != _failed) Dispatcher.UIThread.Post(DecodePhoto);
        gl.BindTexture(GL_TEXTURE_2D, 0);
    }

    /// <summary>In the background; the points are seen until the photo is ready, and also when it cannot be shown.</summary>
    private async void DecodePhoto()
    {
        if (_decoding) return;
        _decoding = true;
        while (_showPhoto && PhotoHere is { } photo && photo.Jpeg != _textureOf && photo.Jpeg != _failed && photo.Jpeg != _decoded?.Jpeg)
        {
            try
            {
                int largest = _largestTexture;
                var (rgba, width, height) = await Task.Run(() => photo.Decode(largest));
                if (PhotoHere?.Jpeg == photo.Jpeg) _decoded = (photo.Jpeg, rgba, width, height);
            }
            catch (Exception) { _failed = photo.Jpeg; } // too little memory, for example: not tried again
            RequestNextFrameRendering();
        }
        _decoding = false;
    }
}

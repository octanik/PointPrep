using Avalonia;
using Avalonia.Media.Imaging;
using Avalonia.Platform;
using PointPrep.Core.Geometry;

namespace PointPrep.Viewer;

/// <summary>
/// A photo of everything around a scanner. Equirectangular: in the frame of <see cref="Pose"/> the centre is +X, right is
/// clockwise from above and Z is up. Black at the top and the bottom means that there is no photo.
/// </summary>
/// <param name="Pose">From the frame of the scanner, which is at its origin, to the scene.</param>
public sealed record Panorama(RigidTransform Pose, byte[] Jpeg, int Width)
{
    private const byte Dark = 12;
    private const int Edge = 8; // a block of JPEG: the black spreads that far into the photo

    /// <summary>RGBA; transparent where there is no photo. The height is half of the width.</summary>
    internal unsafe (byte[] Rgba, int Width, int Height) Decode(int largest)
    {
        using var stream = new MemoryStream(Jpeg);
        using var bitmap = Width > largest ? WriteableBitmap.DecodeToWidth(stream, largest) : WriteableBitmap.Decode(stream);
        using var source = bitmap.Lock();
        var (width, height) = (source.Size.Width, source.Size.Height);
        int red = source.Format == PixelFormat.Rgba8888 ? 0 : 2; // otherwise BGRA
        var rgba = new byte[4 * width * height];
        var (address, rowBytes) = (source.Address, source.RowBytes);
        Parallel.For(0, height, y =>
        {
            var from = new ReadOnlySpan<byte>((byte*)address + (long)y * rowBytes, 4 * width);
            var to = rgba.AsSpan(4 * y * width, 4 * width);
            for (int i = 0; i < to.Length; i += 4)
                (to[i], to[i + 1], to[i + 2], to[i + 3]) = (from[i + red], from[i + 1], from[i + 2 - red], 255);
        });
        ClearMissing(rgba, width, height);
        return (rgba, width, height);
    }

    /// <summary>Makes the black from the top and from the bottom up to the photo transparent; black inside the photo stays.</summary>
    public static void ClearMissing(byte[] rgba, int width, int height)
    {
        foreach (bool top in (bool[])[true, false])
        {
            var photo = new bool[width];
            var edge = new int[width];
            Array.Fill(edge, Edge);
            bool any = true;
            for (int row = 0; row < height && any; row++)
            {
                any = false;
                int start = 4 * width * (top ? row : height - 1 - row);
                for (int x = 0; x < width; x++)
                {
                    int i = start + 4 * x;
                    photo[x] |= rgba[i] >= Dark || rgba[i + 1] >= Dark || rgba[i + 2] >= Dark;
                    if (photo[x] && edge[x]-- <= 0) { edge[x] = 0; continue; }
                    rgba[i + 3] = 0;
                    any = true;
                }
            }
        }
    }

    /// <summary>One triangle that covers the view, 6 floats per corner: the place on the screen (−1..1) and the direction seen
    /// there in the frame of the scanner. The directions are not of unit length, so that they are right also between the corners.</summary>
    public static float[] Triangle(OrbitCamera camera, double width, double height, RigidTransform pose)
    {
        var (toScanner, forward) = (pose.Inverse(), OrbitCamera.ToVec3(camera.Forward));
        var data = new List<float>();
        foreach (var (x, y) in ((int, int)[])[(0, 0), (2, 0), (0, 2)])
        {
            var d = camera.Ray(x * width, y * height, width, height).Direction;
            d = toScanner.Rotate(d / d.Dot(forward));
            data.AddRange([2 * x - 1, 1 - 2 * y, 0, (float)d.X, (float)d.Y, (float)d.Z]);
        }
        return [.. data];
    }
}

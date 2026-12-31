using PointPrep.Core;
using PointPrep.Core.Geometry;
using SkiaSharp;

namespace PointPrep.Scanner;

/// <summary>
/// Equirectangular panorama seen from the scanner. The distance measured in each direction decides where the photos are
/// sampled, so near objects line up although the cameras are not at the centre of rotation.
/// </summary>
public static class PanoramaRenderer
{
    private const int GridWidth = 1440, GridHeight = 720; // 0.25° cells for the distance map
    private const double Sharpness = 30;

    /// <summary>Unit vector of a panorama position (0..1): the centre is +X, right is clockwise from above, Z is up.</summary>
    public static Vec3 Direction(double u, double v)
    {
        double azimuth = (0.5 - u) * 2 * Math.PI, elevation = (0.5 - v) * Math.PI, c = Math.Cos(elevation);
        return new(c * Math.Cos(azimuth), c * Math.Sin(azimuth), Math.Sin(elevation));
    }

    /// <returns>JPEG and the share of pixels covered by the photos (the rest is black).</returns>
    public static (byte[] Jpeg, double Coverage) Render(Station station, PhotoSet photos, int width, int quality = 90)
    {
        int height = width / 2;
        var distance = DistanceMap(station.Cloud);
        var pixels = new byte[4 * width * height];
        long covered = 0;
        Parallel.For(0, height, () => 0L, (y, _, count) =>
        {
            for (int x = 0; x < width; x++)
            {
                double u = (x + 0.5) / width, v = (y + 0.5) / height;
                int at = 4 * (y * width + x);
                pixels[at + 3] = 255;
                if (!photos.Sample(Direction(u, v) * Interpolate(distance, u, v), Sharpness, out var rgb, out bool _)) continue;
                pixels[at] = (byte)(rgb.X + 0.5); pixels[at + 1] = (byte)(rgb.Y + 0.5); pixels[at + 2] = (byte)(rgb.Z + 0.5);
                count++;
            }
            return count;
        }, count => Interlocked.Add(ref covered, count));

        var info = new SKImageInfo(width, height, SKColorType.Rgba8888, SKAlphaType.Opaque);
        using var image = SKImage.FromPixelCopy(info, pixels);
        using var data = image.Encode(SKEncodedImageFormat.Jpeg, quality);
        return (data.ToArray(), (double)covered / width / height);
    }

    /// <summary>Median-like distance per cell; empty cells take the value of the closest measured cell.</summary>
    private static float[] DistanceMap(PointCloud cloud)
    {
        var map = new float[GridWidth * GridHeight];
        for (int i = 0; i < cloud.Count; i++)
        {
            var p = cloud[i];
            double r = p.Length;
            if (r < 1e-6) continue;
            int x = Math.Min(GridWidth - 1, (int)((0.5 - Math.Atan2(p.Y, p.X) / (2 * Math.PI)) * GridWidth));
            int y = Math.Min(GridHeight - 1, (int)((0.5 - Math.Asin(Math.Clamp(p.Z / r, -1, 1)) / Math.PI) * GridHeight));
            ref float cell = ref map[y * GridWidth + x];
            if (cell == 0 || r < cell) cell = (float)r;
        }

        var queue = new Queue<int>(Enumerable.Range(0, map.Length).Where(i => map[i] > 0));
        while (queue.TryDequeue(out int i))
        {
            int x = i % GridWidth, y = i / GridWidth;
            Spread(y * GridWidth + (x + 1) % GridWidth);
            Spread(y * GridWidth + (x + GridWidth - 1) % GridWidth);
            if (y > 0) Spread(i - GridWidth);
            if (y < GridHeight - 1) Spread(i + GridWidth);
            void Spread(int j) { if (map[j] == 0) { map[j] = map[i]; queue.Enqueue(j); } }
        }

        // 3×3 median removes single stray points.
        var smooth = new float[map.Length];
        Parallel.For(0, GridHeight, y =>
        {
            Span<float> window = stackalloc float[9];
            for (int x = 0; x < GridWidth; x++)
            {
                int n = 0;
                for (int dy = -1; dy <= 1; dy++)
                    for (int dx = -1; dx <= 1; dx++)
                        window[n++] = map[Math.Clamp(y + dy, 0, GridHeight - 1) * GridWidth + (x + dx + GridWidth) % GridWidth];
                window.Sort();
                smooth[y * GridWidth + x] = window[4];
            }
        });
        return smooth;
    }

    private static double Interpolate(float[] map, double u, double v)
    {
        double x = u * GridWidth - 0.5 + GridWidth, y = Math.Clamp(v * GridHeight - 0.5, 0, GridHeight - 1.001);
        int xi = (int)x, yi = (int)y, x0 = xi % GridWidth, x1 = (xi + 1) % GridWidth;
        double fx = x - xi, fy = y - yi;
        return (map[yi * GridWidth + x0] * (1 - fx) + map[yi * GridWidth + x1] * fx) * (1 - fy)
             + (map[(yi + 1) * GridWidth + x0] * (1 - fx) + map[(yi + 1) * GridWidth + x1] * fx) * fy;
    }
}

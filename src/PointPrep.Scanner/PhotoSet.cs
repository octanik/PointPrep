using PointPrep.Core;
using PointPrep.Core.Geometry;
using SkiaSharp;

namespace PointPrep.Scanner;

/// <summary>
/// The photos of one station, ready for sampling a colour in any direction. Every photo has a coarse depth map made of the
/// station's own points: a camera sits some centimetres off the laser, so it may see a near object in front of the point.
/// </summary>
public sealed class PhotoSet
{
    private const int DepthCell = 40;          // full resolution pixels, about the spacing of the points
    private const double MaxAngle = 1.1;       // radians from the optical axis
    private const float HiddenWeight = 1e-4f;  // a hidden point still gets a colour if nothing better exists

    private readonly View[] _views;

    private sealed record View(Camera Camera, RigidTransform FromStation, int FullWidth, int FullHeight,
                               byte[] Pixels, int Width, int Height, float[] Depth, int DepthWidth, int DepthHeight);

    private PhotoSet(View[] views) => _views = views;

    /// <param name="fullDetail">Decode at half instead of quarter size (for panoramas wider than the quarter size supports).</param>
    public static PhotoSet Load(Station station, Calibration calibration, bool fullDetail = false)
    {
        var usable = station.Photos.Where(p => calibration.Cameras.ContainsKey(p.Camera)).ToArray();
        return new PhotoSet(usable.AsParallel().AsOrdered().Select(p => LoadView(p, station.Cloud, calibration, fullDetail)).ToArray());
    }

    private static View LoadView(Photo photo, PointCloud cloud, Calibration calibration, bool fullDetail)
    {
        using var codec = SKCodec.Create(photo.Path) ?? throw new InvalidDataException($"Cannot read the photo '{photo.Path}'.");
        var size = codec.GetScaledDimensions(fullDetail ? 0.5f : 0.25f);
        var info = new SKImageInfo(size.Width, size.Height, SKColorType.Rgba8888, SKAlphaType.Opaque);
        var pixels = new byte[info.BytesSize];
        SKCodecResult result;
        unsafe { fixed (byte* p = pixels) result = codec.GetPixels(info, (nint)p); }
        if (result != SKCodecResult.Success) throw new InvalidDataException($"The photo '{photo.Path}' is damaged ({result}).");

        var camera = calibration.Cameras[photo.Camera];
        var fromStation = calibration.StationToCamera(photo);
        int fullWidth = codec.Info.Width, fullHeight = codec.Info.Height;
        int w = fullWidth / DepthCell + 1, h = fullHeight / DepthCell + 1;
        var depth = new float[w * h];
        Array.Fill(depth, float.PositiveInfinity);
        for (int i = 0; i < cloud.Count; i++)
        {
            var c = fromStation.Apply(cloud[i]);
            if (!InView(c)) continue;
            var (u, v) = camera.Project(c);
            int x = (int)Math.Floor(u / DepthCell), y = (int)Math.Floor(v / DepthCell);
            float d = (float)c.Length;
            for (int yy = Math.Max(0, y - 1); yy <= Math.Min(h - 1, y + 1); yy++)
                for (int xx = Math.Max(0, x - 1); xx <= Math.Min(w - 1, x + 1); xx++)
                    if (d < depth[yy * w + xx]) depth[yy * w + xx] = d;
        }
        return new View(camera, fromStation, fullWidth, fullHeight, pixels, size.Width, size.Height, depth, w, h);
    }

    private static bool InView(Vec3 c) => c.Z > 0 && c.X * c.X + c.Y * c.Y < Tan2 * c.Z * c.Z;
    private static readonly double Tan2 = Math.Pow(Math.Tan(MaxAngle), 2);

    /// <summary>
    /// Colour of a point in the station frame. <paramref name="sharpness"/> favours the photo whose centre is closest: a high
    /// value gives narrow seams, a low one smooth transitions.
    /// </summary>
    /// <returns>False when no photo covers the point; <paramref name="hidden"/> when all of them see something in front.</returns>
    public bool Sample(Vec3 point, double sharpness, out Vec3 rgb, out bool hidden)
    {
        double r = 0, g = 0, b = 0, sum = 0;
        hidden = true;
        foreach (var view in _views)
        {
            var c = view.FromStation.Apply(point);
            if (!InView(c)) continue;
            var (u, v) = view.Camera.Project(c);
            double edge = Math.Min(Math.Min(u, view.FullWidth - u), Math.Min(v, view.FullHeight - v));
            if (edge < 8) continue;
            double angle = Math.Atan2(Math.Sqrt(c.X * c.X + c.Y * c.Y), c.Z);
            double weight = Math.Exp(-sharpness * angle * angle) * Math.Min(1, edge / 400);
            double distance = c.Length;
            float nearest = view.Depth[(int)(v / DepthCell) * view.DepthWidth + (int)(u / DepthCell)];
            if (distance > nearest * 1.06 + 0.03) weight *= HiddenWeight;
            else hidden = false;

            double x = Math.Clamp(u / view.FullWidth * view.Width - 0.5, 0, view.Width - 1.001);
            double y = Math.Clamp(v / view.FullHeight * view.Height - 0.5, 0, view.Height - 1.001);
            int xi = (int)x, yi = (int)y, at = 4 * (yi * view.Width + xi), below = at + 4 * view.Width;
            double fx = x - xi, fy = y - yi, w00 = (1 - fx) * (1 - fy) * weight, w10 = fx * (1 - fy) * weight, w01 = (1 - fx) * fy * weight, w11 = fx * fy * weight;
            var p = view.Pixels;
            r += w00 * p[at] + w10 * p[at + 4] + w01 * p[below] + w11 * p[below + 4];
            g += w00 * p[at + 1] + w10 * p[at + 5] + w01 * p[below + 1] + w11 * p[below + 5];
            b += w00 * p[at + 2] + w10 * p[at + 6] + w01 * p[below + 2] + w11 * p[below + 6];
            sum += weight;
        }
        rgb = sum > 0 ? new Vec3(r, g, b) / sum : Vec3.Zero;
        hidden &= sum > 0;
        return sum > 0;
    }
}

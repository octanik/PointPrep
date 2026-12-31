using PointPrep.Core;
using PointPrep.Core.Geometry;

namespace PointPrep.Scanner;

/// <summary>Where the colours of a station came from (number of points).</summary>
public readonly record struct ColorStatistics(int Photo, int OtherStation, int Estimated, int Grey);

/// <summary>Colours points from the photos. Geometry, intensity and the number of points never change.</summary>
public static class Colorizer
{
    private const double Sharpness = 12, BorrowDistance = 0.03;
    private enum Source : byte { None, Hidden, Photo }

    /// <param name="placements">Final station placements, used for borrowing colours from the other stations.</param>
    /// <param name="photos">Photo sets by station; null when a station has none.</param>
    public static ColorStatistics[] Colorize(IReadOnlyList<Station> stations, IReadOnlyList<RigidTransform> placements,
                                             IReadOnlyList<PhotoSet?> photos)
    {
        var sources = new Source[stations.Count][];
        for (int s = 0; s < stations.Count; s++)
        {
            var cloud = stations[s].Cloud;
            var rgb = new byte[3 * cloud.Count];
            var source = sources[s] = new Source[cloud.Count];
            if (photos[s] is { } set)
                Parallel.For(0, cloud.Count, i =>
                {
                    if (!set.Sample(cloud[i], Sharpness, out var c, out bool hidden)) return;
                    Store(rgb, i, c);
                    source[i] = hidden ? Source.Hidden : Source.Photo;
                });
            cloud.Rgb = rgb;
        }

        // Points without a clear view: the same surface may have been photographed from another station.
        var seen = Enumerable.Range(0, stations.Count).AsParallel().AsOrdered().Select(s =>
        {
            var cloud = stations[s].Cloud;
            var index = Enumerable.Range(0, cloud.Count).Where(i => sources[s][i] == Source.Photo).ToArray();
            return (Index: index, Tree: new KdTree(Pick(cloud.Xyz, index)));
        }).ToArray();

        var result = new ColorStatistics[stations.Count];
        for (int s = 0; s < stations.Count; s++)
        {
            var cloud = stations[s].Cloud;
            var others = Enumerable.Range(0, stations.Count).Where(o => o != s)
                .Select(o => (Station: o, ToOther: placements[o].Inverse() * placements[s])).ToArray();
            int borrowed = 0, estimated = 0, grey = 0;
            Parallel.For(0, cloud.Count, i =>
            {
                if (sources[s][i] == Source.Photo) return;
                double best = BorrowDistance;
                (int Station, int Point) from = (-1, -1);
                foreach (var (o, toOther) in others)
                    if (seen[o].Tree.Nearest(toOther.Apply(cloud[i]), best, out double d) is >= 0 and var k)
                        (best, from) = (d, (o, seen[o].Index[k]));
                if (from.Station >= 0)
                {
                    Array.Copy(stations[from.Station].Cloud.Rgb!, 3 * from.Point, cloud.Rgb!, 3 * i, 3);
                    Interlocked.Increment(ref borrowed);
                }
                else if (sources[s][i] == Source.Hidden) Interlocked.Increment(ref estimated);
                else
                {
                    double v = 255 * cloud.Intensity[i];
                    Store(cloud.Rgb!, i, new(v, v, v));
                    Interlocked.Increment(ref grey);
                }
            });
            result[s] = new(cloud.Count - borrowed - estimated - grey, borrowed, estimated, grey);
        }
        return result;
    }

    private static float[] Pick(float[] xyz, int[] index)
    {
        var picked = new float[3 * index.Length];
        for (int k = 0; k < index.Length; k++) Array.Copy(xyz, 3 * index[k], picked, 3 * k, 3);
        return picked;
    }

    private static void Store(byte[] rgb, int i, Vec3 c) =>
        (rgb[3 * i], rgb[3 * i + 1], rgb[3 * i + 2]) = ((byte)(c.X + 0.5), (byte)(c.Y + 0.5), (byte)(c.Z + 0.5));
}

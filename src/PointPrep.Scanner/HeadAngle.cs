namespace PointPrep.Scanner;

/// <summary>
/// Angle of the scanner head as a function of time. The encoder reports steps of 0.1 degrees (2 mm at one metre), so a line is
/// fitted to the samples around the asked time.
/// </summary>
public sealed class HeadAngle
{
    private const double Window = 0.06, MaxGap = 0.2, Step = 0.1;

    private readonly double[] _time, _angle;
    private readonly double[][] _sum; // running sums of 1, t, a, t², t·a, to fit any window at once

    /// <param name="samples">Time in seconds and angle in degrees; the zero may be passed.</param>
    public HeadAngle(IEnumerable<(double Time, double Angle)> samples)
    {
        var all = samples.Where(s => double.IsFinite(s.Time) && double.IsFinite(s.Angle)).OrderBy(s => s.Time).DistinctBy(s => s.Time).ToArray();
        // 360 and 0 are the same direction: make the angle continuous.
        for (int i = 1; i < all.Length; i++) all[i].Angle = all[i - 1].Angle + Math.IEEERemainder(all[i].Angle - all[i - 1].Angle, 360);
        // Only the turn itself: at rest one direction would be measured over and over again.
        int first = 0, last = all.Length - 1;
        while (first < last && Math.Abs(all[first + 1].Angle - all[0].Angle) < Step / 2) first++;
        while (last > first && Math.Abs(all[last - 1].Angle - all[^1].Angle) < Step / 2) last--;
        if (last - first < 10) throw new InvalidDataException("The scanner head does not turn in the raw data.");

        _time = all[first..(last + 1)].Select(s => s.Time).ToArray();
        _angle = all[first..(last + 1)].Select(s => s.Angle).ToArray();
        _sum = Enumerable.Range(0, 5).Select(_ => new double[_time.Length + 1]).ToArray();
        for (int i = 0; i < _time.Length; i++)
        {
            double t = _time[i] - _time[0], a = _angle[i];
            double[] v = [1, t, a, t * t, t * a];
            for (int k = 0; k < 5; k++) _sum[k][i + 1] = _sum[k][i] + v[k];
        }
    }

    public double Start => _time[0];
    public double End => _time[^1];
    /// <summary>Degrees turned from the start to the end.</summary>
    public double Range => Math.Abs(_angle[^1] - _angle[0]);

    /// <summary>Degrees, not limited to 0…360; NaN outside the turn and inside gaps of the encoder data.</summary>
    public double At(double time)
    {
        if (!(time >= Start && time <= End)) return double.NaN;
        int next = Lower(time), previous = _time[next] == time ? next : next - 1;
        if (_time[next] - _time[previous] > MaxGap) return double.NaN;
        // The window is always symmetric about the time; near the ends of the turn, where the speed changes, it gets narrower.
        double half = Math.Min(Window, Math.Max(0.02, Math.Min(time - Start, End - time)));
        int lo = Math.Min(Lower(time - half), previous), hi = Math.Max(Lower(time + half), next + 1);
        double S(int k) => _sum[k][hi] - _sum[k][lo];
        double n = S(0), t = S(1), a = S(2), d = n * S(3) - t * t;
        double slope = d > 1e-12 ? (n * S(4) - t * a) / d : 0;
        return a / n + slope * (time - Start - t / n);
    }

    /// <summary>The first sample at or after the time.</summary>
    private int Lower(double time)
    {
        int i = Array.BinarySearch(_time, time);
        return i < 0 ? ~i : i;
    }
}

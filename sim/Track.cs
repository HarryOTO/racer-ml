using System.Numerics;

namespace RacerML.Sim;

/// <summary>
/// A closed racetrack described by a centerline (a looping list of points) and a constant half-width.
/// A position is "on track" if it is within HalfWidth of the centerline.
/// Nothing here draws anything, so it can run headless during training.
/// </summary>
public class Track
{
    private readonly Vector2[] _points;
    private readonly float[] _arc;   // _arc[i] = distance along the centerline from point 0 to point i

    public IReadOnlyList<Vector2> Centerline => _points;
    public float HalfWidth { get; }
    public int Count => _points.Length;
    public float TotalLength { get; }

    /// <summary>Where a car should start: on the first centerline point.</summary>
    public Vector2 StartPosition => _points[0];

    /// <summary>The direction a car should face at the start, in radians (toward the second point).</summary>
    public float StartHeading
    {
        get
        {
            Vector2 d = _points[1] - _points[0];
            return MathF.Atan2(d.Y, d.X);
        }
    }

    public Track(IEnumerable<Vector2> centerline, float halfWidth)
    {
        _points = centerline.ToArray();
        if (_points.Length < 3)
            throw new ArgumentException("A track needs at least 3 centerline points.");

        HalfWidth = halfWidth;

        _arc = new float[_points.Length];
        float total = 0f;
        for (int i = 0; i < _points.Length; i++)
        {
            _arc[i] = total;
            total += Vector2.Distance(_points[i], _points[(i + 1) % _points.Length]);
        }
        TotalLength = total;
    }

    // ---------- Ready-made tracks ----------

    /// <summary>A plain oval. Good for first tests.</summary>
    public static Track Oval(Vector2 center, float radiusX, float radiusY, float halfWidth, int points = 120)
    {
        var pts = new List<Vector2>();
        for (int i = 0; i < points; i++)
        {
            float a = 2f * MathF.PI * i / points;
            pts.Add(center + new Vector2(radiusX * MathF.Cos(a), radiusY * MathF.Sin(a)));
        }
        return new Track(pts, halfWidth);
    }

    /// <summary>
    /// A lumpy loop with several bends. Train on one track and test on a different one
    /// (change lobes or wobble) to check that the car learned to drive and did not memorize.
    /// </summary>
    public static Track Wavy(Vector2 center, float baseRadius, float wobble, int lobes, float halfWidth, int points = 180)
    {
        var pts = new List<Vector2>();
        for (int i = 0; i < points; i++)
        {
            float a = 2f * MathF.PI * i / points;
            float r = baseRadius * (1f + wobble * MathF.Sin(lobes * a));
            pts.Add(center + new Vector2(r * MathF.Cos(a), r * MathF.Sin(a)));
        }
        return new Track(pts, halfWidth);
    }

    // ---------- Queries ----------

    /// <summary>
    /// Finds the centerline point nearest to p and how far p is from the centerline.
    /// Pass the car's previous index as <paramref name="hint"/> to search only a small window around it
    /// (much faster during training). Without a hint, every point is checked.
    /// </summary>
    public (int Index, float Distance) Nearest(Vector2 p, int hint = -1, int window = 12)
    {
        int best = 0;
        float bestSq = float.MaxValue;

        if (hint < 0)
        {
            for (int i = 0; i < _points.Length; i++)
                Consider(i);
        }
        else
        {
            for (int k = -window; k <= window; k++)
                Consider(Wrap(hint + k));
        }

        // Point-to-point distance is slightly too large between points, so measure to the
        // two line segments touching the nearest point for a smooth edge.
        float dPrev = DistanceToSegment(p, _points[Wrap(best - 1)], _points[best]);
        float dNext = DistanceToSegment(p, _points[best], _points[Wrap(best + 1)]);
        return (best, MathF.Min(dPrev, dNext));

        void Consider(int i)
        {
            float sq = Vector2.DistanceSquared(p, _points[i]);
            if (sq < bestSq)
            {
                bestSq = sq;
                best = i;
            }
        }
    }

    public bool IsOnTrack(Vector2 p, int hint = -1)
    {
        return Nearest(p, hint).Distance <= HalfWidth;
    }

    /// <summary>
    /// Distance in pixels the car moved forward along the track between two centerline indices.
    /// Positive means forward, negative means backward, and it handles the wrap at the start line.
    /// Summing this each step gives a progress number that is useful for fitness.
    /// </summary>
    public float AdvanceDistance(int fromIndex, int toIndex)
    {
        float d = _arc[toIndex] - _arc[fromIndex];
        if (d > TotalLength / 2f) d -= TotalLength;
        else if (d < -TotalLength / 2f) d += TotalLength;
        return d;
    }

    /// <summary>
    /// Casts a ray and returns how far it travels before leaving the track, up to maxRange.
    /// It steps forward in small increments, so there is no line intersection math.
    /// This is the simulated range sensor, similar to a lidar beam.
    /// </summary>
    public float CastRay(Vector2 origin, float angle, float maxRange, float stepSize = 3f)
    {
        var dir = new Vector2(MathF.Cos(angle), MathF.Sin(angle));
        for (float t = 0f; t < maxRange; t += stepSize)
        {
            if (!IsOnTrack(origin + dir * t))
                return t;
        }
        return maxRange;
    }

    // ---------- Helpers ----------

    private int Wrap(int i)
    {
        int n = _points.Length;
        return ((i % n) + n) % n;
    }

    private static float DistanceToSegment(Vector2 p, Vector2 a, Vector2 b)
    {
        Vector2 ab = b - a;
        float lenSq = ab.LengthSquared();
        if (lenSq < 1e-6f) return Vector2.Distance(p, a);
        float t = Math.Clamp(Vector2.Dot(p - a, ab) / lenSq, 0f, 1f);
        return Vector2.Distance(p, a + ab * t);
    }
}
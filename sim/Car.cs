using System.Numerics;

namespace RacerML.Sim;

/// <summary>A simple car: position, heading, and speed. No drawing code lives here.</summary>
public class Car
{
    private const float Length = 20f;   // distance between axles; smaller = tighter turning
    private const float Accel = 300f;   // pixels/s^2 at full throttle
    private const float Drag = 1.0f;    // top speed is roughly Accel / Drag = 300 px/s
    public const float MaxSpeed = Accel / Drag;

    public Vector2 Position { get; private set; }
    public float Heading { get; private set; }   // radians; 0 points right, increases clockwise on screen
    public float Speed { get; private set; }
    public bool Crashed { get; set; }

    public int LastIndex { get; set; }
    public float Progress { get; set; }

    public Car(Vector2 start, float heading)
    {
        Position = start;
        Heading = heading;
    }

    /// <param name="throttle">-1 (brake/reverse) to 1 (full throttle)</param>
    /// <param name="steer">steering angle in radians; negative turns left, positive turns right</param>
    public void Step(float throttle, float steer, float dt)
    {
        Speed += (throttle * Accel - Drag * Speed) * dt;
        steer /= 1 + MathF.Abs(Speed) / MaxSpeed;
        Heading += Speed / Length * MathF.Tan(steer) * dt;
        Position += new Vector2(MathF.Cos(Heading), MathF.Sin(Heading)) * Speed * dt;
    }
}
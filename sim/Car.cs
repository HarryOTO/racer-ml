using System.Numerics;

namespace RacerML.Sim;

/// <summary>A semi-simple car: position, heading, and speed. No drawing code lives here.</summary>
public class Car
{
    // ----- Forces (pixels and seconds) -----
    private const float Accel = 300f;            // full-throttle acceleration (px/s^2)
    private const float BrakeDecel = 400f;       // full-brake deceleration; stronger than acceleration
    private const float RollingDrag = 0.2f;      // drag that grows with speed
    private const float AirDrag = 0.0035f;       // drag that grows with speed squared; sets top speed
    private const float MaxLateralAccel = 400f;  // grip: the most sideways acceleration the tires can hold (px/s^2)


    private const float Length = 20f;   // distance between axles; smaller = tighter turning
    public static readonly float MaxSpeed = (-RollingDrag + MathF.Sqrt(RollingDrag * RollingDrag + 4 * AirDrag * Accel)) / (2 * AirDrag);
    public const float MaxSteer = 0.5f;
    private const float SteerRate = 5f;

    public Vector2 Position { get; private set; }
    public float Heading { get; private set; }   // radians; 0 points right, increases clockwise on screen
    public float Speed { get; private set; }
    public float SteerAngle { get; private set; } // where the wheels actually point right now
    public bool Crashed { get; set; }

    public int LastIndex { get; set; }
    public float Progress { get; set; }

    public Car(Vector2 start, float heading)
    {
        Position = start;
        Heading = heading;
    }

    /// <param name="throttle">-1 (brake/reverse) to 1 (full throttle)</param>
    /// <param name="steer">-1 (full left) to 1 (full right)</param>
    public void Step(float throttle, float steer, float dt)
    {
        throttle = Math.Clamp(throttle, -1f, 1f);
        steer = Math.Clamp(steer, -1f, 1f);
        steer *= MaxSteer;

        // 1. The wheels move toward the requested angle at a limited rate, not instantly.
        float maxChange = SteerRate * dt;
        SteerAngle += Math.Clamp(steer - SteerAngle, -maxChange, maxChange);

        // 2. Speed: engine or brakes, minus drag. Braking while moving forward is stronger than accelerating.
        float force = throttle * (throttle < 0f && Speed > 0f ? BrakeDecel : Accel);
        float drag = RollingDrag * Speed + AirDrag * Speed * MathF.Abs(Speed);
        Speed += (force - drag) * dt;

        // 3. Turning: the wheel angle sets how tightly the car wants to curve (curvature = 1 / turn radius).
        //    Sideways acceleration is speed^2 * curvature, and the tires can only hold MaxLateralAccel.
        //    Going too fast means the car cannot turn as tightly as the wheels ask (understeer).
        float curvature = MathF.Tan(SteerAngle) / Length;
        float maxCurvature = MaxLateralAccel / MathF.Max(Speed * Speed, 1f);
        curvature = Math.Clamp(curvature, -maxCurvature, maxCurvature);

        // 4. Move using the average heading over the step. This follows a curve far more
        //    accurately than using the heading from before or after the step.
        float newHeading = Heading + Speed * curvature * dt;
        float midHeading = 0.5f * (Heading + newHeading);
        Position += new Vector2(MathF.Cos(midHeading), MathF.Sin(midHeading)) * Speed * dt;
        Heading = newHeading;
    }
}
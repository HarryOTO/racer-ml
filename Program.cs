using System.Numerics;
using Raylib_cs;
using RacerML.Sim;

// ---------- Settings ----------
const int ScreenW = 1000;
const int ScreenH = 700;
const float Dt = 1f / 60f;          // simulation time step (seconds)
const float MaxSteer = 0.35f;       // radians; find appropriate steer
const float RayRange = 200f;

// ---------- World ----------
Track OvalTrack = Track.Oval(new Vector2(500, 350), 350, 220, halfWidth: 40); // Normal oval (indy 500)
Track ReverseOvalTrack = Track.Oval(new Vector2(500, 350), 350, -220, halfWidth: 40); // Reversed oval, left turns instead of right???
Track EightTrack = Track.Wavy(new Vector2(500, 350), 150, 0.65f, 2, halfWidth: 30); // Figure 8 track (but doesn't cross in the middle, that would break the sensors)
Track StarTrack = Track.Wavy(new Vector2(500, 350), 200, 0.35f, 5, halfWidth: 20); // Star track  (like patrick star lowkey)
var track = OvalTrack;

Car car = NewCar();
int lastIndex = 0;
float progress = 0f;

bool autopilot = false;

// Sensor directions in degrees, relative to the way the car faces.
float[] rayAngles = { -60f, -30f, 0f, 30f, 60f};

// ---------- Window and main loop ----------
Raylib.InitWindow(ScreenW, ScreenH, "RacerAI");
Raylib.SetTargetFPS(60);

float accumulator = 0f;

while (!Raylib.WindowShouldClose())
{
    // UPDATE: advance the simulation in fixed Dt steps.
    // The accumulator keeps the simulation speed correct even if a frame runs long.
    accumulator = MathF.Min(accumulator + Raylib.GetFrameTime(), 0.25f);
    while (accumulator >= Dt)
    {
        Update();
        accumulator -= Dt;
    }

    if (Raylib.IsKeyPressed(KeyboardKey.R)) Reset();
    if (Raylib.IsKeyPressed(KeyboardKey.X)) autopilot = !autopilot;

    // Change track layout (w/ reset)
    if (Raylib.IsKeyPressed(KeyboardKey.One)) ChangeTrack(OvalTrack);
    if (Raylib.IsKeyPressed(KeyboardKey.Two)) ChangeTrack(ReverseOvalTrack);
    if (Raylib.IsKeyPressed(KeyboardKey.Three)) ChangeTrack(EightTrack);
    if (Raylib.IsKeyPressed(KeyboardKey.Four)) ChangeTrack(StarTrack);

    // DRAW: paint back to front. Later draws cover earlier ones.
    Raylib.BeginDrawing();
    Raylib.ClearBackground(new Color(20, 22, 26, 255));

    DrawTrack();
    DrawRays();
    DrawCar();
    DrawHud();

    Raylib.EndDrawing();
}

Raylib.CloseWindow();

// ---------- Simulation ----------

Car NewCar() => new Car(track.StartPosition, track.StartHeading);

void Reset()
{
    car = NewCar();
    lastIndex = 0;
    progress = 0f;
}

void ChangeTrack(Track newTrack) 
{
    track = newTrack;
    Reset();
}

void Update()
{
    
    if (car.Crashed) return;

    if (autopilot) {

        // Driven by baseline "model"
        float leftAngle = car.Heading + rayAngles[1] * MathF.PI / 180f;
        float leftDist = track.CastRay(car.Position, leftAngle, RayRange);
        
        float rightAngle = car.Heading + rayAngles[3] * MathF.PI / 180f;
        float rightDist = track.CastRay(car.Position, rightAngle, RayRange);
        
        float frontDist = track.CastRay(car.Position, car.Heading, RayRange);

        // double for faster speed, tested and no crashes so far
        float throttle = float.Clamp(2*frontDist / RayRange, -1, 1);

        float steer = float.Clamp(0.03f * (rightDist - leftDist), -MaxSteer, MaxSteer);

        // For future debugging:
        // Console.WriteLine("Left: " + leftDist + " and Right: " + rightDist + " so Steer: " + steer);

        car.Step(throttle, steer, Dt);

    } else {

        // Hand-driven
        float throttle = 0f;
        float steer = 0f;
        if (Raylib.IsKeyDown(KeyboardKey.Up)) throttle += 1f;
        if (Raylib.IsKeyDown(KeyboardKey.Down)) throttle -= 1f;
        if (Raylib.IsKeyDown(KeyboardKey.Left)) steer -= MaxSteer;
        if (Raylib.IsKeyDown(KeyboardKey.Right)) steer += MaxSteer;

        car.Step(throttle, steer, Dt);

    }
    var (index, _) = track.Nearest(car.Position, lastIndex);
    progress += track.AdvanceDistance(lastIndex, index);
    lastIndex = index;

    if (!track.IsOnTrack(car.Position, lastIndex)) car.Crashed = true;
}

// ---------- Drawing ----------

void DrawTrack()
{
    // Draw the road twice: first slightly wider in light gray (the edge line),
    // then the real width in dark gray on top.
    DrawRoad(track.HalfWidth + 3f, new Color(220, 220, 220, 255));
    DrawRoad(track.HalfWidth, new Color(50, 54, 60, 255));

    // Start/finish line: a short line across the road at the first centerline point.
    Vector2 p = track.Centerline[0];
    Vector2 dir = Vector2.Normalize(track.Centerline[1] - p);
    Vector2 normal = new Vector2(-dir.Y, dir.X);   // rotate 90 degrees
    Raylib.DrawLineEx(p - normal * track.HalfWidth, p + normal * track.HalfWidth, 4f, Color.White);
}

void DrawRoad(float radius, Color color)
{
    var pts = track.Centerline;
    for (int i = 0; i < pts.Count; i++)
    {
        Vector2 a = pts[i];
        Vector2 b = pts[(i + 1) % pts.Count];
        Raylib.DrawLineEx(a, b, radius * 2f, color);   // a thick segment
        Raylib.DrawCircleV(a, radius, color);          // a round cap that fills the joints
    }
}

void DrawRays()
{
    foreach (float deg in rayAngles)
    {
        float angle = car.Heading + deg * MathF.PI / 180f;
        float dist = track.CastRay(car.Position, angle, RayRange);
        Vector2 end = car.Position + new Vector2(MathF.Cos(angle), MathF.Sin(angle)) * dist;
        Raylib.DrawLineV(car.Position, end, Color.Green);
        Raylib.DrawCircleV(end, 3f, Color.Green);
    }
}

void DrawCar()
{
    // DrawRectanglePro rotates around "origin", measured from the rectangle's top-left.
    // Putting the origin at the rectangle's center makes the car spin about its middle.
    var body = new Rectangle(car.Position.X, car.Position.Y, 24f, 12f);
    var origin = new Vector2(12f, 6f);
    float degrees = car.Heading * 180f / MathF.PI;   // Raylib rotation is in degrees
    Raylib.DrawRectanglePro(body, origin, degrees, car.Crashed ? Color.Red : Color.Orange);

    // A white dot on the front shows which way the car faces.
    Vector2 nose = car.Position + new Vector2(MathF.Cos(car.Heading), MathF.Sin(car.Heading)) * 12f;
    Raylib.DrawCircleV(nose, 3f, Color.White);
}

void DrawHud()
{
    Raylib.DrawText($"Speed: {car.Speed:F0} px/s", 20, 20, 20, Color.White);
    Raylib.DrawText($"Progress: {progress / track.TotalLength * 100f:F0}% of a lap", 20, 46, 20, Color.White);
    Raylib.DrawText("Arrow keys drive, R resets", 20, ScreenH - 72, 18, Color.Gray);
    Raylib.DrawText("Press X to toggle autopilot", 20, ScreenH - 48, 18, Color.Gray);
    Raylib.DrawText("Press 1-4 to change track", 20, ScreenH - 24, 18, Color.Gray);
    if (car.Crashed)
        Raylib.DrawText("Crashed. Press R to restart.", 20, 72, 20, Color.Red);
}
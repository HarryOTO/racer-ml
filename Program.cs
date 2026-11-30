using System.Numerics;
using Raylib_cs;
using RacerML.Sim;
using System.Reflection.Metadata;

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
Track WobbleTrack = Track.Wavy(new Vector2(500, 350), 300, 0.15f, 18, halfWidth: 25); // Wobble track  (like patrick star lowkey)
Track GrandPrixTrack = new Track(Circuits.GrandPrix, 30);

var track = OvalTrack;

Car playerCar = NewCar();
Car mlCar = NewCar();

NeuralNetwork net = new NeuralNetwork(6, 6, 2);
Evolution evolutionSim = new Evolution(track, Dt);
Car[] simCars = new Car[evolutionSim.getPopulation()];

bool simulation = false;
bool autopilot = false;
bool replay = false;

// Sensor directions in degrees, relative to the way the car faces.
float[] rayAngles = { -60f, -30f, 0f, 30f, 60f};

float time = 0f;

float displayFitness = 0f;
float displayTime = 0f;

// ---------- Window and main loop ----------
Raylib.InitWindow(ScreenW, ScreenH, "RacerAI");
Raylib.SetTargetFPS(60);

float accumulator = 0f;

InitEvo();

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
    if (Raylib.IsKeyPressed(KeyboardKey.B)) RunEvo(1);
    if (Raylib.IsKeyPressed(KeyboardKey.N)) RunEvo(10);
    if (Raylib.IsKeyPressed(KeyboardKey.M)) RunEvo(100);
    if (Raylib.IsKeyPressed(KeyboardKey.K)) ToggleReplay();
    if (Raylib.IsKeyPressed(KeyboardKey.L)) evolutionSim.saveFittest();
    if (Raylib.IsKeyPressed(KeyboardKey.P)) ToggleSimulation();

    // Change track layout (w/ reset)
    if (Raylib.IsKeyPressed(KeyboardKey.One)) ChangeTrack(OvalTrack);
    if (Raylib.IsKeyPressed(KeyboardKey.Two)) ChangeTrack(ReverseOvalTrack);
    if (Raylib.IsKeyPressed(KeyboardKey.Three)) ChangeTrack(EightTrack);
    if (Raylib.IsKeyPressed(KeyboardKey.Four)) ChangeTrack(StarTrack);
    if (Raylib.IsKeyPressed(KeyboardKey.Five)) ChangeTrack(WobbleTrack);
    if (Raylib.IsKeyPressed(KeyboardKey.Six)) ChangeTrack(GrandPrixTrack);

    // DRAW: paint back to front. Later draws cover earlier ones.
    Raylib.BeginDrawing();
    Raylib.ClearBackground(new Color(20, 22, 26, 255));

    DrawTrack();
    if (simulation)
    {
        DrawSimulation();
    }
    else if (replay) {
        DrawCar(mlCar, Color.SkyBlue); 
        DrawRays();
    }
    DrawCar(playerCar, Color.DarkPurple);
    DrawHud();

    Raylib.EndDrawing();
}

Raylib.CloseWindow();

// ---------- Simulation ----------

Car NewCar() => new Car(track.StartPosition, track.StartHeading);

void Reset()
{
    playerCar = NewCar();
    time = 0;
    if (replay) ToggleReplay(true);
    if (simulation) ToggleSimulation(true);
}

void ChangeTrack(Track newTrack) 
{
    track = newTrack;
    if (evolutionSim != null)
    {
        evolutionSim.changeTrack(newTrack);
        evolutionSim.evaluateGen(true);
    }
    Reset();
}

void ToggleReplay(bool on = false)
{
    replay = on ? on : !replay;
    if (replay && evolutionSim != null)
    {
        mlCar = NewCar();
        net.SetWeights(evolutionSim.getIndividualByFittest(1).weights);
    }
    
}

void Update()
{
    time += Dt;

    if (!simulation && replay && !mlCar.Crashed)
    {
        float[] inputs = new float[6];
        inputs[0] = mlCar.Speed / Car.MaxSpeed;
        for (int i = 0; i < rayAngles.Length; i++)
        {
            float dist = track.CastRay(mlCar.Position, mlCar.Heading + rayAngles[i] * MathF.PI / 180f, RayRange);
            inputs[i + 1] = dist / RayRange;
        }

        float[] outputs = net.Forward(inputs);

        mlCar.Step(outputs[0], outputs[1], Dt);

        var (mlIndex, _) = track.Nearest(mlCar.Position, mlCar.LastIndex);
        mlCar.Progress += track.AdvanceDistance(mlCar.LastIndex, mlIndex);
        mlCar.LastIndex = mlIndex;

        if (!track.IsOnTrack(mlCar.Position, mlCar.LastIndex)) mlCar.Crashed = true;
    }

    if (simulation) UpdateSimulation();

    if (playerCar.Crashed) return;

    if (autopilot) {

        // Driven by baseline "model"
        float leftAngle = playerCar.Heading + rayAngles[1] * MathF.PI / 180f;
        float leftDist = track.CastRay(playerCar.Position, leftAngle, RayRange);
        
        float rightAngle = playerCar.Heading + rayAngles[3] * MathF.PI / 180f;
        float rightDist = track.CastRay(playerCar.Position, rightAngle, RayRange);
        
        float frontDist = track.CastRay(playerCar.Position, playerCar.Heading, RayRange);

        // double for faster speed, tested and no crashes so far
        float throttle = float.Clamp(2 * frontDist / RayRange, -1, 1);

        float steer = float.Clamp(0.03f * (rightDist - leftDist), -MaxSteer, MaxSteer);

        // For future debugging:
        // Console.WriteLine("Left: " + leftDist + " and Right: " + rightDist + " so Steer: " + steer);

        playerCar.Step(throttle, steer, Dt);

    } else {

        // Hand-driven
        float throttle = 0f;
        float steer = 0f;
        if (Raylib.IsKeyDown(KeyboardKey.Up)) throttle += 1f;
        if (Raylib.IsKeyDown(KeyboardKey.Down)) throttle -= 1f;
        if (Raylib.IsKeyDown(KeyboardKey.Left)) steer -= MaxSteer;
        if (Raylib.IsKeyDown(KeyboardKey.Right)) steer += MaxSteer;

        playerCar.Step(throttle, steer, Dt);

    }
    (var index, _) = track.Nearest(playerCar.Position, playerCar.LastIndex);
    playerCar.Progress += track.AdvanceDistance(playerCar.LastIndex, index);
    playerCar.LastIndex = index;

    if (!track.IsOnTrack(playerCar.Position, playerCar.LastIndex)) playerCar.Crashed = true;

    if (playerCar.Progress >= track.TotalLength)
    {
        UpdateLapStats(playerCar);
        playerCar.Progress = track.AdvanceDistance(0, index);
    }
}

void UpdateLapStats(Car car)
{
    displayFitness = evolutionSim.Evaluate(playerCar.Progress, time, false);
    displayTime = time;
    time = 0;
}

void ToggleSimulation(bool on = false)
{
    simulation = on ? on : !simulation;
    if (simulation)
    {
        for (int i = 0; i < simCars.Length; i++)
        {
            simCars[i] = NewCar();
        }
    }
}

void UpdateSimulation()
{
    float[] inputs = new float[6];
    for (int i = 0; i < simCars.Length; i++)
    {
        // skip crashed cars
        if (simCars[i].Crashed) continue;
        inputs[0] = simCars[i].Speed / Car.MaxSpeed;
        for (int j = 0; j < rayAngles.Length; j++)
        {
            float dist = track.CastRay(simCars[i].Position, simCars[i].Heading + rayAngles[j] * MathF.PI / 180f, RayRange);
            inputs[j + 1] = dist / RayRange;
        }

        net.SetWeights(evolutionSim.getIndividualByFittest(i+1).weights);
        float[] outputs = net.Forward(inputs);

        simCars[i].Step(outputs[0], outputs[1], Dt);

        var (mlIndex, _) = track.Nearest(simCars[i].Position, simCars[i].LastIndex);
        simCars[i].Progress += track.AdvanceDistance(simCars[i].LastIndex, mlIndex);
        simCars[i].LastIndex = mlIndex;

        if (!track.IsOnTrack(simCars[i].Position, simCars[i].LastIndex)) simCars[i].Crashed = true;
    }
}

void InitEvo()
{
    evolutionSim = new Evolution(track, Dt);
    evolutionSim.evaluateGen();
}

void RunEvo(int generations)
{
    if (evolutionSim != null) {
        for (int i = 0; i < generations; i++)
        {
            evolutionSim.newGen();
            evolutionSim.evaluateGen();
        }
        if (replay) ToggleReplay(true);
        if (simulation) ToggleSimulation(true);
    }
    Console.WriteLine("Evolution complete");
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

void DrawRays(bool opaque = true)
{
    Color rayColor = opaque ? Color.Green : new Color(0, 228, 48, 100);
    foreach (float deg in rayAngles)
    {
        float angle = mlCar.Heading + deg * MathF.PI / 180f;
        float dist = track.CastRay(mlCar.Position, angle, RayRange);
        Vector2 end = mlCar.Position + new Vector2(MathF.Cos(angle), MathF.Sin(angle)) * dist;
        Raylib.DrawLineV(mlCar.Position, end, rayColor);
        Raylib.DrawCircleV(end, 3f, rayColor);
    }
}

void DrawCar(Car car, Color color)
{
    // DrawRectanglePro rotates around "origin", measured from the rectangle's top-left.
    // Putting the origin at the rectangle's center makes the car spin about its middle.
    var body = new Rectangle(car.Position.X, car.Position.Y, 24f, 12f);
    var origin = new Vector2(12f, 6f);
    float degrees = car.Heading * 180f / MathF.PI;   // Raylib rotation is in degrees
    Raylib.DrawRectanglePro(body, origin, degrees, car.Crashed ? Color.Red : color);

    // A white dot on the front shows which way the car faces.
    Vector2 nose = car.Position + new Vector2(MathF.Cos(car.Heading), MathF.Sin(car.Heading)) * 12f;
    Raylib.DrawCircleV(nose, 3f, Color.White);
}

void DrawSimulation()
{
    for (int i = simCars.Length - 1; i >= 0; i--)
    {
        if (!simCars[i].Crashed)
            DrawCar(simCars[i], new Color(255 * i / simCars.Length, 121, 255 / (i + 1), 255 - (150 * i / simCars.Length)));
    }
}

void DrawHud()
{
    if (!simulation) Raylib.DrawText($"Speed: {playerCar.Speed:F0} px/s", 20, 20, 20, Color.White);
    if (!simulation) Raylib.DrawText($"Progress: {playerCar.Progress / track.TotalLength * 100f:F0}% of a lap", 20, 46, 20, Color.White);
    Raylib.DrawText("Arrow keys drive, R resets", 20, ScreenH - 72, 18, Color.Gray);
    Raylib.DrawText("Press X to toggle autopilot", 20, ScreenH - 48, 18, Color.Gray);
    Raylib.DrawText("Press 1-4 to change track", 20, ScreenH - 24, 18, Color.Gray);
    Raylib.DrawText("Current gen: " + evolutionSim.generationCount, ScreenW - 200, ScreenH - 72, 18, Color.Gray);
    Raylib.DrawText("Best individual: " + evolutionSim.getIndividualByFittest(1).individualID, ScreenW - 200, ScreenH - 48, 18, Color.Gray);
    Raylib.DrawText("Current fitness: " + evolutionSim.getIndividualByFittest(1).fitness, ScreenW - 200, ScreenH - 24, 18, Color.Gray);
    if (!simulation && playerCar.Crashed)
        Raylib.DrawText("Crashed. Press R to restart.", 20, 72, 20, Color.Red);
    if (displayTime != 0) Raylib.DrawText($"Lap Time: {displayTime} seconds", 400, 20, 20, Color.White);
    if (displayFitness != 0) Raylib.DrawText($"Lap Fitness: {displayFitness:F0}", 400, 46, 20, Color.White);
}
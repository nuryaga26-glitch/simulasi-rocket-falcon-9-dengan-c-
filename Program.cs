// ============================================================
// Falcon 9 Rocket Simulation in C#
// Inspired by "Simulating Rockets in C++" (YouTube)
// ============================================================
// Simulates: Liftoff → Gravity Turn → MECO → Stage Separation
//            → Boostback → Entry Burn → Landing (Hoverslam)
// Uses: Euler method integration, 1976 Standard Atmosphere,
//       Newtonian gravity, aerodynamic drag
// Output: Console telemetry + ScottPlot graphs
// ============================================================

using ScottPlot;

// ——————————————————————————————————————
// Physical Constants
// ——————————————————————————————————————
const double G       = 6.674e-11;        // gravitational constant [m³/kg/s²]
const double M_EARTH = 5.972e24;         // Earth mass [kg]
const double R_EARTH = 6.371e6;          // Earth radius [m]
const double g0      = 9.80665;          // standard gravity [m/s²]

// ——————————————————————————————————————
// Falcon 9 First Stage Parameters
// ——————————————————————————————————————
const double THRUST_SL      = 7_607_000; // sea-level thrust, 9 Merlins [N]
const double THRUST_VAC     = 8_227_000; // vacuum thrust [N]
const double ISP_SL         = 282;       // specific impulse sea level [s]
const double ISP_VAC        = 311;       // specific impulse vacuum [s]
const double STAGE1_DRY     = 22_200;    // first stage dry mass [kg]
const double STAGE1_PROP    = 395_700;   // first stage propellant [kg]
const double STAGE2_PAYLOAD = 100_000;   // second stage + payload [kg]
const double DIAMETER       = 3.7;       // rocket diameter [m]
const double CD             = 0.3;       // drag coefficient
const double AREA           = Math.PI * (DIAMETER / 2) * (DIAMETER / 2); // cross-section [m²]

// Landing burn: 1 or 3 engines
const double LANDING_THRUST_1 = 845_000;   // 1 engine landing thrust [N]
const double LANDING_THRUST_3 = 2_535_000; // 3 engine landing thrust [N]

// ——————————————————————————————————————
// 1976 US Standard Atmosphere Model
// ——————————————————————————————————————
static double GetAtmDensity(double altitude)
{
    // Returns air density [kg/m³] at given altitude [m]
    // Simplified model with troposphere, stratosphere layers
    if (altitude < 0) altitude = 0;

    double T, p;

    if (altitude < 11_000)
    {
        // Troposphere
        T = 288.15 - 0.0065 * altitude;
        p = 101325 * Math.Pow(T / 288.15, 5.2559);
    }
    else if (altitude < 25_000)
    {
        // Lower stratosphere (isothermal)
        T = 216.65;
        p = 22632.1 * Math.Exp(-0.000157688 * (altitude - 11_000));
    }
    else if (altitude < 47_000)
    {
        // Upper stratosphere
        T = 216.65 + 0.003 * (altitude - 25_000);
        p = 2488.63 * Math.Pow(216.65 / T, 11.8003);
    }
    else if (altitude < 85_000)
    {
        // Mesosphere
        T = 282.65 - 0.0045 * (altitude - 47_000);
        p = 120.044 * Math.Pow(282.65 / T, -12.2009);
    }
    else
    {
        // Thermosphere — negligible density
        return 0.0;
    }

    return p / (287.058 * T); // ideal gas: ρ = p / (R_specific * T)
}

// ——————————————————————————————————————
// Gravity at altitude
// ——————————————————————————————————————
static double GetGravity(double altitude)
{
    double r = R_EARTH + altitude;
    return G * M_EARTH / (r * r);
}

// ——————————————————————————————————————
// Thrust adjusted for altitude (between sea-level and vacuum)
// ——————————————————————————————————————
static double GetThrust(double altitude, double thrustSL, double thrustVac)
{
    // Linear interpolation based on atmospheric pressure ratio
    double rho = GetAtmDensity(altitude);
    double rho0 = GetAtmDensity(0);
    double pressureRatio = Math.Clamp(rho / rho0, 0, 1);
    return thrustVac + (thrustSL - thrustVac) * pressureRatio;
}

static double GetIsp(double altitude)
{
    double rho = GetAtmDensity(altitude);
    double rho0 = GetAtmDensity(0);
    double pressureRatio = Math.Clamp(rho / rho0, 0, 1);
    return ISP_VAC + (ISP_SL - ISP_VAC) * pressureRatio;
}

// ——————————————————————————————————————
// Aerodynamic drag force
// ——————————————————————————————————————
static double GetDrag(double altitude, double velocity)
{
    double rho = GetAtmDensity(altitude);
    return 0.5 * rho * velocity * Math.Abs(velocity) * CD * AREA;
}

// ——————————————————————————————————————
// Data recording for plots
// ——————————————————————————————————————
List<double> tLog = new();       // time [s]
List<double> altLog = new();     // altitude [m]
List<double> velLog = new();     // velocity [m/s]
List<double> accelLog = new();   // acceleration [m/s²]
List<double> massLog = new();    // mass [kg]
List<double> thrustLog = new();  // thrust [N]
List<double> dragLog = new();    // drag [N]
List<double> downrangeLog = new(); // horizontal distance [m]

// ——————————————————————————————————————
// Simulation variables
// ——————————————————————————————————————
double dt = 0.05;             // time step [s]
double t = 0;                 // time [s]
double altitude = 0;          // altitude [m]
double vVertical = 0;         // vertical velocity [m/s]  (up = positive)
double vHorizontal = 0;       // horizontal velocity [m/s]
double downrange = 0;         // horizontal distance [m]
double propellant = STAGE1_PROP;
double totalMass = STAGE1_DRY + STAGE1_PROP + STAGE2_PAYLOAD;

// Gravity turn parameters
double pitchAngle = 90.0;     // degrees from horizontal (90 = vertical)
double targetPitch = 40.0;    // target pitch at MECO (less horizontal = easier return)

// Phase tracking
FlightPhase phase = FlightPhase.Liftoff;
double mecoTime = 0;
double mecoAltitude = 0;
double mecoDownrange = 0;
double boostbackStartAlt = 0;
double entryBurnStart = 0;
bool propellantDepleted = false;

// MECO conditions
const double MECO_PROP_RESERVE = 0.25; // reserve 25% propellant for return

try { Console.Clear(); } catch { /* non-interactive terminal */ }
Console.WriteLine("╔══════════════════════════════════════════════════════╗");
Console.WriteLine("║       FALCON 9 FIRST STAGE SIMULATION              ║");
Console.WriteLine("║    Liftoff → Gravity Turn → MECO → Boostback →     ║");
Console.WriteLine("║         Entry Burn → Hoverslam Landing             ║");
Console.WriteLine("╚══════════════════════════════════════════════════════╝");
Console.WriteLine();

// ——————————————————————————————————————
// Main simulation loop
// ——————————————————————————————————————
bool running = true;
double nextPrintTime = 0;

while (running)
{
    double gravity = GetGravity(altitude);
    double thrust = 0;
    double drag = 0;
    double speed = Math.Sqrt(vVertical * vVertical + vHorizontal * vHorizontal);

    switch (phase)
    {
        // ———— LIFTOFF: Vertical ascent ————
        case FlightPhase.Liftoff:
        {
            thrust = GetThrust(altitude, THRUST_SL, THRUST_VAC);
            drag = GetDrag(altitude, speed);
            double isp = GetIsp(altitude);
            double mdot = thrust / (isp * g0);

            propellant -= mdot * dt;
            totalMass -= mdot * dt;

            double netForce = thrust - drag - totalMass * gravity;
            double accel = netForce / totalMass;

            vVertical += accel * dt;
            altitude += vVertical * dt;

            // Start gravity turn at ~500 m/s or 10km altitude
            if (vVertical > 500 || altitude > 10_000)
            {
                phase = FlightPhase.GravityTurn;
                PrintPhaseChange("GRAVITY TURN initiated", t, altitude, speed);
            }
            break;
        }

        // ———— GRAVITY TURN: Gradual pitch-over ————
        case FlightPhase.GravityTurn:
        {
            thrust = GetThrust(altitude, THRUST_SL, THRUST_VAC);
            drag = GetDrag(altitude, speed);
            double isp = GetIsp(altitude);
            double mdot = thrust / (isp * g0);

            propellant -= mdot * dt;
            totalMass -= mdot * dt;

            // Gradually pitch over
            double turnRate = 1.5; // degrees per second
            pitchAngle = Math.Max(targetPitch, pitchAngle - turnRate * dt);
            double pitchRad = pitchAngle * Math.PI / 180.0;

            double thrustV = thrust * Math.Sin(pitchRad);
            double thrustH = thrust * Math.Cos(pitchRad);

            // Drag opposes velocity direction
            double dragV = (speed > 0.1) ? drag * (vVertical / speed) : 0;
            double dragH = (speed > 0.1) ? drag * (vHorizontal / speed) : 0;

            double accelV = (thrustV - dragV) / totalMass - gravity;
            double accelH = (thrustH - dragH) / totalMass;

            vVertical += accelV * dt;
            vHorizontal += accelH * dt;
            altitude += vVertical * dt;
            downrange += vHorizontal * dt;

            // MECO when enough propellant is reserved for return
            double propUsed = STAGE1_PROP - propellant;
            if (propUsed >= STAGE1_PROP * (1 - MECO_PROP_RESERVE))
            {
                phase = FlightPhase.MECO;
                mecoTime = t;
                mecoAltitude = altitude;
                mecoDownrange = downrange;
                PrintPhaseChange("MECO — Main Engine Cutoff", t, altitude, speed);
                PrintInfo($"  Propellant remaining: {propellant:N0} kg ({propellant / STAGE1_PROP * 100:F1}%)");
                PrintInfo($"  Downrange: {downrange / 1000:F1} km");
            }
            break;
        }

        // ———— MECO: Coast (stage separation) ————
        case FlightPhase.MECO:
        {
            drag = GetDrag(altitude, speed);
            double dragV = (speed > 0.1) ? drag * (vVertical / speed) : 0;
            double dragH = (speed > 0.1) ? drag * (vHorizontal / speed) : 0;

            // No thrust, only payload detaches
            totalMass = STAGE1_DRY + propellant; // second stage separates

            double accelV = -dragV / totalMass - gravity;
            double accelH = -dragH / totalMass;

            vVertical += accelV * dt;
            vHorizontal += accelH * dt;
            altitude += vVertical * dt;
            downrange += vHorizontal * dt;

            // Start boostback after 10s coast
            if (t - mecoTime > 10)
            {
                phase = FlightPhase.Boostback;
                boostbackStartAlt = altitude;
                PrintPhaseChange("BOOSTBACK BURN — Flipping and burning", t, altitude, speed);
            }
            break;
        }

        // ———— BOOSTBACK: Reverse horizontal velocity ————
        case FlightPhase.Boostback:
        {
            thrust = GetThrust(altitude, THRUST_SL, THRUST_VAC) / 9 * 3; // 3 engines
            drag = GetDrag(altitude, speed);
            double isp = GetIsp(altitude);
            double mdot = thrust / (isp * g0);

            propellant -= mdot * dt;
            totalMass -= mdot * dt;

            // Thrust opposes horizontal velocity (reverse course)
            double thrustH = -Math.Sign(vHorizontal) * thrust * 0.95;
            double thrustV = thrust * 0.05; // slight upward component

            double dragV = (speed > 0.1) ? drag * (vVertical / speed) : 0;
            double dragH = (speed > 0.1) ? drag * (vHorizontal / speed) : 0;

            double accelV = (thrustV - dragV) / totalMass - gravity;
            double accelH = (thrustH - dragH) / totalMass;

            vVertical += accelV * dt;
            vHorizontal += accelH * dt;
            altitude += vVertical * dt;
            downrange += vHorizontal * dt;

            // End boostback when horizontal velocity is reversed enough
            if (Math.Abs(vHorizontal) < 50 || vHorizontal < -200)
            {
                phase = FlightPhase.CoastToEntry;
                PrintPhaseChange("COAST — Waiting for atmosphere", t, altitude, speed);
            }
            break;
        }

        // ———— COAST TO ENTRY: Falling back ————
        case FlightPhase.CoastToEntry:
        {
            drag = GetDrag(altitude, speed);
            double dragV = (speed > 0.1) ? drag * (vVertical / speed) : 0;
            double dragH = (speed > 0.1) ? drag * (vHorizontal / speed) : 0;

            double accelV = -dragV / totalMass - gravity;
            double accelH = -dragH / totalMass;

            vVertical += accelV * dt;
            vHorizontal += accelH * dt;
            altitude += vVertical * dt;
            downrange += vHorizontal * dt;

            // Start entry burn at ~70 km altitude on descent
            if (altitude < 70_000 && vVertical < 0)
            {
                phase = FlightPhase.EntryBurn;
                entryBurnStart = t;
                PrintPhaseChange("ENTRY BURN — 3 engines, slowing down", t, altitude, speed);
            }
            break;
        }

        // ———— ENTRY BURN: 3 engines to slow down ————
        case FlightPhase.EntryBurn:
        {
            thrust = LANDING_THRUST_3;
            drag = GetDrag(altitude, speed);
            double isp = GetIsp(altitude);
            double mdot = thrust / (isp * g0);

            propellant -= mdot * dt;
            totalMass -= mdot * dt;

            // Thrust opposes velocity (retrograde)
            double thrustV = (speed > 0.1) ? -thrust * (vVertical / speed) : thrust;
            double thrustH = (speed > 0.1) ? -thrust * (vHorizontal / speed) : 0;

            double dragV = (speed > 0.1) ? drag * (vVertical / speed) : 0;
            double dragH = (speed > 0.1) ? drag * (vHorizontal / speed) : 0;

            double accelV = (thrustV - dragV) / totalMass - gravity;
            double accelH = (thrustH - dragH) / totalMass;

            vVertical += accelV * dt;
            vHorizontal += accelH * dt;
            altitude += vVertical * dt;
            downrange += vHorizontal * dt;

            // End entry burn after ~15 seconds or when speed drops enough
            if ((t - entryBurnStart > 15) || speed < 400)
            {
                phase = FlightPhase.CoastToLanding;
                PrintPhaseChange("COAST — Grid fins guiding descent", t, altitude, speed);
            }
            break;
        }

        // ———— COAST TO LANDING: Aerodynamic descent ————
        case FlightPhase.CoastToLanding:
        {
            drag = GetDrag(altitude, speed);
            double dragV = (speed > 0.1) ? drag * (vVertical / speed) : 0;
            double dragH = (speed > 0.1) ? drag * (vHorizontal / speed) : 0;

            double accelV = -dragV / totalMass - gravity;
            double accelH = -dragH / totalMass;

            vVertical += accelV * dt;
            vHorizontal += accelH * dt;
            altitude += vVertical * dt;
            downrange += vHorizontal * dt;

            // Start landing burn — calculate hoverslam timing
            // v² = v₀² + 2a·h → need to start when deceleration can stop us
            double landingDecel = LANDING_THRUST_1 / totalMass - gravity;
            double burnAltitude = (vVertical * vVertical) / (2 * landingDecel);

            if (altitude <= burnAltitude * 1.4 && altitude < 8000 && vVertical < 0)
            {
                phase = FlightPhase.LandingBurn;
                PrintPhaseChange("LANDING BURN — Hoverslam! 1 engine", t, altitude, speed);
            }
            break;
        }

        // ———— LANDING BURN: Hoverslam (1 engine) ————
        case FlightPhase.LandingBurn:
        {
            thrust = LANDING_THRUST_1;
            drag = GetDrag(altitude, speed);
            double isp = GetIsp(altitude);
            double mdot = thrust / (isp * g0);

            propellant -= mdot * dt;
            totalMass -= mdot * dt;

            // Thrust straight up
            double dragV = (speed > 0.1) ? drag * (vVertical / speed) : 0;

            double accelV = (thrust - dragV) / totalMass - gravity;
            vVertical += accelV * dt;
            altitude += vVertical * dt;

            // Check landing
            if (altitude <= 0)
            {
                altitude = 0;
                if (Math.Abs(vVertical) < 10)
                {
                    phase = FlightPhase.Landed;
                    PrintPhaseChange("🎯 LANDED SUCCESSFULLY!", t, 0, Math.Abs(vVertical));
                    PrintInfo($"  Landing velocity: {Math.Abs(vVertical):F2} m/s");
                    PrintInfo($"  Propellant remaining: {propellant:N0} kg ({propellant / STAGE1_PROP * 100:F1}%)");
                    running = false;
                }
                else
                {
                    phase = FlightPhase.Crashed;
                    PrintError($"💥 CRASH! Impact velocity: {Math.Abs(vVertical):F1} m/s");
                    running = false;
                }
            }
            break;
        }
    }

    // Safety checks
    if (altitude < 0 && phase != FlightPhase.Landed && phase != FlightPhase.Crashed)
    {
        altitude = 0;
        phase = FlightPhase.Crashed;
        PrintError($"💥 CRASH! Impact velocity: {Math.Abs(vVertical):F1} m/s at T+{t:F1}s");
        running = false;
    }

    if (propellant <= 0)
    {
        propellant = 0;
        if (phase == FlightPhase.Liftoff || phase == FlightPhase.GravityTurn
            || phase == FlightPhase.Boostback || phase == FlightPhase.EntryBurn
            || phase == FlightPhase.LandingBurn)
        {
            PrintError($"⛽ PROPELLANT DEPLETED at T+{t:F1}s, Alt={altitude / 1000:F1} km");
            // Continue without thrust
            if (phase == FlightPhase.LandingBurn)
                phase = FlightPhase.CoastToLanding;
        }
    }

    // Record data
    if (t % 0.5 < dt) // Record every 0.5s
    {
        tLog.Add(t);
        altLog.Add(altitude / 1000); // km
        velLog.Add(speed);
        accelLog.Add(speed > 0.1 && tLog.Count > 1 ? (speed - velLog[^2]) / 0.5 : 0);
        massLog.Add(totalMass);
        thrustLog.Add(thrust / 1000); // kN
        dragLog.Add(drag / 1000);     // kN
        downrangeLog.Add(downrange / 1000); // km
    }

    // Console telemetry print every 5 seconds
    if (t >= nextPrintTime)
    {
        PrintTelemetry(t, phase, altitude, vVertical, vHorizontal, speed, propellant, totalMass, downrange);
        nextPrintTime += 5;
    }

    t += dt;

    // Safety timeout
    if (t > 1200)
    {
        PrintError("Simulation timeout (>20 min)");
        running = false;
    }
}

// ——————————————————————————————————————
// Generate ScottPlot graphs
// ——————————————————————————————————————
Console.WriteLine();
Console.WriteLine("Generating flight profile graphs...");

GeneratePlots();

Console.WriteLine("Graphs saved to c:\\tes\\output\\");

// ——————————————————————————————————————
// Helper methods
// ——————————————————————————————————————

void PrintPhaseChange(string message, double time, double alt, double spd)
{
    Console.WriteLine();
    Console.WriteLine($"  >>> T+{time,7:F1}s | {message}");
    Console.WriteLine($"               | Alt: {alt / 1000:F1} km  |  Speed: {spd:F0} m/s");
}

void PrintInfo(string message)
{
    Console.WriteLine($"               | {message}");
}

void PrintError(string message)
{
    Console.WriteLine($"\n  [ERROR] {message}");
}

void PrintTelemetry(double time, FlightPhase ph, double alt, double vV, double vH, double spd, double prop, double mass, double dr)
{
    string phaseStr = ph switch
    {
        FlightPhase.Liftoff         => "LIFTOFF   ",
        FlightPhase.GravityTurn     => "GRAV TURN ",
        FlightPhase.MECO            => "MECO/COAST",
        FlightPhase.Boostback       => "BOOSTBACK ",
        FlightPhase.CoastToEntry    => "COAST     ",
        FlightPhase.EntryBurn       => "ENTRY BURN",
        FlightPhase.CoastToLanding  => "COAST/GRID",
        FlightPhase.LandingBurn     => "HOVERSLAM ",
        _ => "          "
    };

    Console.Write($"  T+{time,7:F1}s ");
    Console.Write($"[{phaseStr}] ");
    Console.Write($"Alt: {alt / 1000,8:F2} km | ");
    Console.Write($"Vv: {vV,8:F1} m/s | ");
    Console.Write($"Vh: {vH,8:F1} m/s | ");
    Console.Write($"Fuel: {prop / STAGE1_PROP * 100,5:F1}% | ");
    Console.WriteLine($"Range: {dr / 1000,7:F1} km");
}

void GeneratePlots()
{
    string outputDir = Path.Combine(@"c:\tes", "output");
    Directory.CreateDirectory(outputDir);

    double[] timeArr = tLog.ToArray();
    double[] altArr = altLog.ToArray();
    double[] velArr = velLog.ToArray();
    double[] thrustArr = thrustLog.ToArray();
    double[] dragArr = dragLog.ToArray();
    double[] massArr = massLog.ToArray();
    double[] downrangeArr = downrangeLog.ToArray();

    // ——— 1. Altitude vs Time ———
    {
        var plt = new Plot();
        var sig = plt.Add.Scatter(timeArr, altArr);
        sig.Color = ScottPlot.Color.FromHex("#FF6B35");
        sig.LineWidth = 2;
        sig.MarkerSize = 0;
        plt.Title("Altitude vs Time");
        plt.XLabel("Time [s]");
        plt.YLabel("Altitude [km]");
        plt.SavePng(Path.Combine(outputDir, "1_altitude.png"), 1200, 600);
    }

    // ——— 2. Velocity vs Time ———
    {
        var plt = new Plot();
        var sig = plt.Add.Scatter(timeArr, velArr);
        sig.Color = ScottPlot.Color.FromHex("#2EC4B6");
        sig.LineWidth = 2;
        sig.MarkerSize = 0;
        plt.Title("Speed vs Time");
        plt.XLabel("Time [s]");
        plt.YLabel("Speed [m/s]");
        plt.SavePng(Path.Combine(outputDir, "2_velocity.png"), 1200, 600);
    }

    // ——— 3. Thrust & Drag vs Time ———
    {
        var plt = new Plot();
        var t1 = plt.Add.Scatter(timeArr, thrustArr);
        t1.Color = ScottPlot.Color.FromHex("#FF6B35");
        t1.LineWidth = 2;
        t1.MarkerSize = 0;
        t1.LegendText = "Thrust [kN]";
        var d1 = plt.Add.Scatter(timeArr, dragArr);
        d1.Color = ScottPlot.Color.FromHex("#4ECDC4");
        d1.LineWidth = 2;
        d1.MarkerSize = 0;
        d1.LegendText = "Drag [kN]";
        plt.Title("Thrust & Drag vs Time");
        plt.XLabel("Time [s]");
        plt.YLabel("Force [kN]");
        plt.ShowLegend();
        plt.SavePng(Path.Combine(outputDir, "3_forces.png"), 1200, 600);
    }

    // ——— 4. Mass vs Time ———
    {
        var plt = new Plot();
        var sig = plt.Add.Scatter(timeArr, massArr);
        sig.Color = ScottPlot.Color.FromHex("#E71D36");
        sig.LineWidth = 2;
        sig.MarkerSize = 0;
        plt.Title("Mass vs Time");
        plt.XLabel("Time [s]");
        plt.YLabel("Mass [kg]");
        plt.SavePng(Path.Combine(outputDir, "4_mass.png"), 1200, 600);
    }

    // ——— 5. Altitude vs Downrange (Trajectory) ———
    {
        var plt = new Plot();
        var sig = plt.Add.Scatter(downrangeArr, altArr);
        sig.Color = ScottPlot.Color.FromHex("#FFE66D");
        sig.LineWidth = 2;
        sig.MarkerSize = 0;
        plt.Title("Flight Trajectory (Altitude vs Downrange)");
        plt.XLabel("Downrange [km]");
        plt.YLabel("Altitude [km]");
        plt.SavePng(Path.Combine(outputDir, "5_trajectory.png"), 1200, 600);
    }
}

// ——————————————————————————————————————
// Enum must be after top-level statements
// ——————————————————————————————————————
enum FlightPhase
{
    Liftoff,
    GravityTurn,
    MECO,
    Boostback,
    CoastToEntry,
    EntryBurn,
    CoastToLanding,
    LandingBurn,
    Landed,
    Crashed
}

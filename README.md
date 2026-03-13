# 6-DOF Fixed-Wing UAV Flight Simulator

A full 6-degree-of-freedom rigid body flight dynamics simulator for a fixed-wing UAV in MATLAB, with PID autopilot, trim solver, stability analysis, and Monte Carlo wind-gust sensitivity analysis.

## Features

- **6-DOF Rigid Body EOM** - Quaternion-based equations of motion with flat-earth assumption
- **Stability-Derivative Aero Model** - Full longitudinal + lateral-directional aerodynamics (Nelson/Cessna 172 data)
- **Trim Solver** - `fsolve`-based trim for angle of attack, elevator, and thrust at any airspeed/altitude
- **Linearization & Mode Analysis** - Numerical perturbation Jacobians, eigenvalue extraction, identification of short period, phugoid, dutch roll, roll subsidence, spiral modes
- **7-Loop Cascaded PID Autopilot** - Altitude hold, heading hold, speed hold with back-calculation anti-windup, derivative-on-measurement, command prefiltering, and first-order actuator dynamics with rate limiting
- **Waypoint Guidance** - Multi-waypoint navigation with arrival detection and loiter orbit at final waypoint
- **3D Flight Animation** - Interactive playback with play/pause, speed control, timeline scrubbing, drone tracking, and real-time flight metrics panel
- **Dryden Wind Gust Model** - Band-limited filtered noise for turbulence simulation
- **Monte Carlo Analysis** - N-run gust sensitivity with statistical summaries
- **Stability Sweep** - Eigenvalue locus and damping ratio vs airspeed plots

## Setup

1. Clone the repo and open the project folder in MATLAB
2. Add the scripts folder to your path:
   ```matlab
   addpath("scripts");
   ```
3. Verify your toolboxes:
   ```matlab
   ver("aero");   % Aerospace Toolbox
   ver("optim");  % Optimization Toolbox
   ```

## Running the Simulation

### Basic trimmed flight

```matlab
run("scripts/init_params.m");                    % Load aircraft parameters
trimState = trim_solver(params, 18.0, 100);      % Trim at 18 m/s, 100m altitude
run("scripts/run_sim.m");                        % Simulate (holds trim by default)
run("scripts/plot_results.m");                   % Plot state and control histories
```

### Autopilot demo (altitude step, heading change, combined + gusts)

```matlab
run("scripts/demo_maneuvers.m");    % Runs 3 scenarios, generates 4 figures
```

### 3D flight animation

```matlab
% Run a sim first (or use results from demo_maneuvers)
animate_flight(results, TimeScaling=10);              % 10x playback speed
animate_flight(results, TimeScaling=5, Downsample=5); % Smoother, slower
```

Controls: Play/Pause, speed selector (1x/2x/5x/10x), timeline slider, Track toggle (centers view on drone), model size slider. Right panel shows altitude, airspeed, Euler angles, and control surfaces with a time cursor synced to playback.

### Stability analysis

```matlab
run("scripts/init_params.m");
plot_stability_sweep(params);       % Eigenvalue locus and damping vs airspeed
```

### Monte Carlo wind-gust analysis

```matlab
run("scripts/init_params.m");
mcResults = monte_carlo(params, 100, [0.5 1.0 2.0]);  % 100 runs × 3 gust levels
```

### Waypoint navigation with loiter

```matlab
run("scripts/init_params.m");
trimState = trim_solver(params, params.U0, params.alt0);

% 3 waypoints with loiter orbit at the final waypoint
waypoints = [300 200 110; 300 600 120; 600 600 100];
commands = waypoint_guidance(waypoints, ArrivalRadius=40, LoiterRadius=100);

controlFunc = autopilot(trimState, params, commands);
params.t_end = 200;
run("scripts/run_sim.m");
animate_flight(results, TimeScaling=10, Waypoints=waypoints);
```

### Custom autopilot scenario

```matlab
run("scripts/init_params.m");
trimState = trim_solver(params, params.U0, params.alt0);

% Define commands (function handles or scalars)
commands.altitudeCmd = @(t) 100 + 50*(t >= 5);   % +50m step at t=5s
commands.headingCmd  = @(t) deg2rad(20)*(t >= 10); % +20° heading at t=10s

controlFunc = autopilot(trimState, params, commands);
params.t_end = 60;
run("scripts/run_sim.m");
run("scripts/plot_results.m");
```

### Run all validation

```matlab
runtests("tests");               % 20 formal tests (matlab.unittest)
run("debug/debug_trim.m");      % Trim vs hand calcs
run("debug/debug_modes.m");     % Eigenvalues vs textbook
run("debug/debug_altitude_hold.m"); % Autopilot altitude step
run("debug/debug_heading_hold.m");  % Autopilot heading change
```

## Project Structure

```
scripts/           Core simulation code
  init_params.m      Aircraft parameters and aero derivatives
  eom6dof.m          Quaternion-based 6-DOF rigid body EOM
  aeroForcesAndMoments.m  Stability-derivative aero model
  atmosphere.m       ISA standard atmosphere
  gravityNed.m       Body-frame gravity via quaternion rotation
  trim_solver.m      fsolve trim solver
  linearize.m        Numerical perturbation linearization
  analyze_modes.m    Eigenvalue mode identification
  pid_controller.m   Discrete PID with anti-windup
  autopilot.m        7-loop cascaded PID autopilot
  waypoint_guidance.m  Multi-waypoint guidance with loiter orbit
  wind_gust.m        Discrete Dryden-like turbulence model
  monte_carlo.m      Monte Carlo gust analysis runner
  run_sim.m          RK4 integration loop
  plot_results.m     State/control time history plots
  plot_stability_sweep.m  Eigenvalue locus vs airspeed
  demo_maneuvers.m   Autopilot demonstration scenarios
  animate_flight.m   Interactive 3D animation with playback controls and metrics

debug/             Validation scripts (headless, assert-based)
  debug_init_params.m    Parameter consistency
  debug_atmosphere.m     ISA validation
  debug_gravity.m        Body-frame gravity
  debug_aero.m           Aero forces and sign conventions
  debug_eom.m            Free fall, quaternion, pitch moment
  debug_trim.m           Trim vs hand calculations
  debug_trimmed_flight.m Zero-drift steady-state
  debug_elevator_step.m  Elevator step response
  debug_linearize.m      Linearized model validation
  debug_modes.m          Mode analysis vs textbook
  debug_pitch_hold.m     Pitch/altitude autopilot
  debug_altitude_hold.m  50m altitude step
  debug_heading_hold.m   30° heading change
  debug_monte_carlo.m    Gust model + MC runner
  debug_waypoint.m       Waypoint guidance + loiter
  debug_animate.m        3D animation validation

docs/derivations/  Hand-calc derivation documents
tests/             Formal test suite (matlab.unittest)
data/              Saved parameters and results
```

## Validation

| Layer | What | How |
|-------|------|-----|
| Formal tests (20) | Trim, stability modes, energy conservation | `runtests("tests")` |
| Debug scripts (16) | Per-function regression checks | `run("debug/debug_*.m")` |
| Hand calculations | Trim + mode approximations vs solver | `docs/derivations/hand_calcs.m` |

## Autopilot Performance

| Maneuver | Metric | Value |
|----------|--------|-------|
| +50m altitude step | Steady-state error | 0.00 m |
| | Overshoot | 6.4% |
| | Settling time (2m band) | 24 s |
| | Max elevator | 3.5° |
| | Max climb rate | 3.9 m/s |
| +30° heading change | Steady-state error | 0.03° |
| | Overshoot | 6.5% |
| | Max bank angle | 14.9° |

## Requirements

- MATLAB R2024b+ (tested on R2025b)
- Aerospace Toolbox (eul2quat, quatmultiply)
- Optimization Toolbox (fsolve)

## References

- Nelson, R.C. *Flight Stability and Automatic Control*, 2nd Ed, 1998
- Stevens, B.L. & Lewis, F.L. *Aircraft Control and Simulation*, 3rd Ed

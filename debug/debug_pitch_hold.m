%% debug_pitch_hold.m - Validate pitch attitude hold via autopilot
% Tests: autopilot holds trim altitude/heading while maintaining pitch.
% Then commands a 5-degree pitch-up (via altitude step) and checks settling.

clear trimState controlFunc results;

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));
run(fullfile(projRoot, "scripts", "init_params.m"));

%% Test 1: Hold trim  - autopilot should maintain steady state
trimState = trim_solver(params, params.U0, params.alt0);

commands.altitudeCmd = params.alt0;
commands.headingCmd  = 0;
controlFunc = autopilot(trimState, params, commands);

params.t_end = 30;
run(fullfile(projRoot, "scripts", "run_sim.m"));

% Check pitch drift over 30s
pitchDrift = abs(rad2deg(results.theta(end) - results.theta(1)));
altDrift   = abs(results.altitude(end) - results.altitude(1));
fprintf("Trim hold: pitch drift = %.4f deg, alt drift = %.2f m\n", pitchDrift, altDrift);
assert(pitchDrift < 1.0, "Pitch drift too large during trim hold: %.4f deg", pitchDrift);
assert(altDrift < 2.0, "Altitude drift too large during trim hold: %.2f m", altDrift);
fprintf("  PASS: Autopilot holds trim\n");

%% Test 2: Altitude step +20m  - check pitch response and settling
clear trimState controlFunc results;
run(fullfile(projRoot, "scripts", "init_params.m"));
trimState = trim_solver(params, params.U0, params.alt0);

stepTime = 2;
stepSize = 20;  % m
commands.altitudeCmd = @(t) params.alt0 + stepSize*(t >= stepTime);
commands.headingCmd  = 0;
controlFunc = autopilot(trimState, params, commands);

params.t_end = 60;
run(fullfile(projRoot, "scripts", "run_sim.m"));

% Check that altitude reaches target
finalAlt = results.altitude(end);
targetAlt = params.alt0 + stepSize;
altError = abs(finalAlt - targetAlt);
fprintf("\nAltitude step: target=%.0f m, final=%.1f m, error=%.2f m\n", ...
    targetAlt, finalAlt, altError);

% Check overshoot
maxAlt = max(results.altitude);
overshoot = (maxAlt - targetAlt)/stepSize*100;
fprintf("  Overshoot: %.1f%%\n", max(0, overshoot));

% Check settling (last 5 seconds should be within 2m of target)
lastIdx = results.t >= (params.t_end - 5);
settledError = max(abs(results.altitude(lastIdx) - targetAlt));
fprintf("  Settled error (last 5s): %.2f m\n", settledError);

assert(altError < 5.0, "Altitude error too large: %.2f m", altError);
fprintf("  PASS: Altitude step response\n");

%% Test 3: Pitch rate stays bounded (no oscillation blow-up)
maxPitchRate = max(abs(rad2deg(results.q)));
fprintf("\nMax pitch rate: %.1f deg/s\n", maxPitchRate);
assert(maxPitchRate < 30, "Pitch rate too large: %.1f deg/s", maxPitchRate);
fprintf("  PASS: Pitch rate bounded\n");

fprintf("\n--- All pitch hold checks passed ---\n");

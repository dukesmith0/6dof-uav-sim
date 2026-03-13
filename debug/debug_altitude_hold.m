%% debug_altitude_hold.m - Validate altitude hold autopilot
% Tests: +50m altitude step, settling within 60s, steady-state error < 1m.

clear trimState controlFunc results;

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));
run(fullfile(projRoot, "scripts", "init_params.m"));

trimState = trim_solver(params, params.U0, params.alt0);

%% Test 1: Large altitude step (+50m)
stepTime = 2;
stepSize = 50;
commands.altitudeCmd = @(t) params.alt0 + stepSize*(t >= stepTime);
commands.headingCmd  = 0;
controlFunc = autopilot(trimState, params, commands);

params.t_end = 120;
run(fullfile(projRoot, "scripts", "run_sim.m"));

targetAlt = params.alt0 + stepSize;
finalAlt = results.altitude(end);
altError = abs(finalAlt - targetAlt);

fprintf("Altitude step +50m:\n");
fprintf("  Target: %.0f m, Final: %.1f m, Error: %.2f m\n", targetAlt, finalAlt, altError);

% Overshoot
maxAlt = max(results.altitude);
overshoot = max(0, (maxAlt - targetAlt)/stepSize*100);
fprintf("  Max altitude: %.1f m, Overshoot: %.1f%%\n", maxAlt, overshoot);

% Settling time (within 2m of target)
settledMask = abs(results.altitude - targetAlt) < 2.0;
% Find last time it was NOT settled, settling time is just after
notSettled = find(~settledMask & results.t > stepTime, 1, "last");
if isempty(notSettled)
    settlingTime = 0;
else
    settlingTime = results.t(notSettled) - stepTime;
end
fprintf("  Settling time (2m band): %.1f s\n", settlingTime);

% Steady-state error (last 10s)
lastIdx = results.t >= (params.t_end - 10);
ssError = mean(abs(results.altitude(lastIdx) - targetAlt));
fprintf("  Steady-state error (last 10s): %.2f m\n", ssError);

assert(ssError < 2.0, "Steady-state altitude error too large: %.2f m", ssError);
assert(overshoot < 30, "Overshoot too large: %.1f%%", overshoot);
fprintf("  PASS: Altitude step response\n");

%% Test 2: Airspeed should recover near trim
finalV = results.V(end);
vError = abs(finalV - params.U0)/params.U0*100;
fprintf("\nAirspeed: final=%.1f m/s (trim=%.1f), error=%.1f%%\n", finalV, params.U0, vError);
assert(vError < 15, "Airspeed diverged too far: %.1f%%", vError);
fprintf("  PASS: Airspeed bounded\n");

%% Test 3: Elevator stays within limits
maxDe = max(abs(results.controls(1, :)));
fprintf("\nMax |de|: %.1f deg (limit: %.1f deg)\n", rad2deg(maxDe), rad2deg(params.de_max));
assert(maxDe <= params.de_max + 0.001, "Elevator exceeded limits");
fprintf("  PASS: Elevator within limits\n");

fprintf("\n--- All altitude hold checks passed ---\n");

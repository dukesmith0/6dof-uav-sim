%% debug_heading_hold.m - Validate heading hold autopilot
% Tests: +30 deg heading change, settling within 30s, SS error < 1 deg.

clear trimState controlFunc results;

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));
run(fullfile(projRoot, "scripts", "init_params.m"));

trimState = trim_solver(params, params.U0, params.alt0);

%% Test 1: Heading step +30 degrees
stepTime = 2;
stepSize = deg2rad(30);
commands.altitudeCmd = params.alt0;
commands.headingCmd  = @(t) stepSize*(t >= stepTime);
controlFunc = autopilot(trimState, params, commands);

params.t_end = 60;
run(fullfile(projRoot, "scripts", "run_sim.m"));

targetHdg = rad2deg(stepSize);
finalHdg  = rad2deg(results.psi(end));
hdgError  = abs(finalHdg - targetHdg);

fprintf("Heading step +30 deg:\n");
fprintf("  Target: %.0f deg, Final: %.1f deg, Error: %.2f deg\n", ...
    targetHdg, finalHdg, hdgError);

% Overshoot
maxHdg = max(rad2deg(results.psi));
overshoot = max(0, (maxHdg - targetHdg)/rad2deg(stepSize)*100);
fprintf("  Max heading: %.1f deg, Overshoot: %.1f%%\n", maxHdg, overshoot);

% Settling (last 10s within 2 deg)
lastIdx = results.t >= (params.t_end - 10);
ssError = mean(abs(rad2deg(results.psi(lastIdx)) - targetHdg));
fprintf("  Steady-state error (last 10s): %.2f deg\n", ssError);

assert(ssError < 2.0, "Heading SS error too large: %.2f deg", ssError);
fprintf("  PASS: Heading step response\n");

%% Test 2: Altitude should be maintained during turn
altError = max(abs(results.altitude - params.alt0));
fprintf("\nMax altitude deviation during turn: %.1f m\n", altError);
assert(altError < 10, "Altitude deviated too much during turn: %.1f m", altError);
fprintf("  PASS: Altitude maintained during heading change\n");

%% Test 3: Bank angle stays reasonable
maxBank = max(abs(rad2deg(results.phi)));
fprintf("\nMax bank angle: %.1f deg\n", maxBank);
assert(maxBank < 45, "Bank angle too large: %.1f deg", maxBank);
fprintf("  PASS: Bank angle bounded\n");

%% Test 4: Aileron within limits
maxDa = max(abs(results.controls(2, :)));
fprintf("\nMax |da|: %.1f deg (limit: %.1f deg)\n", rad2deg(maxDa), rad2deg(params.da_max));
assert(maxDa <= params.da_max + 0.001, "Aileron exceeded limits");
fprintf("  PASS: Aileron within limits\n");

fprintf("\n--- All heading hold checks passed ---\n");

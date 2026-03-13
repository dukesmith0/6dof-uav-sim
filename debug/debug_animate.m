%% debug_animate.m - Validate 3D flight animation
% Tests: animate_flight function loads, binds data, and runs without error.

clear trimState controlFunc results;

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));

%% Test 1: Function exists and has correct signature
assert(exist("animate_flight", "file") == 2, "animate_flight.m not found on path");
fprintf("PASS: animate_flight.m found\n");

%% Test 2: Missing field detection
badResults = struct("t", 0:0.1:1, "xN", zeros(1, 11));
try
    animate_flight(badResults);
    error("Should have thrown on missing fields");
catch ME
    assert(contains(ME.identifier, "missingField"), ...
        "Expected missingField error, got: %s", ME.identifier);
end
fprintf("PASS: Missing field validation works\n");

%% Test 3: Run with real data (short sim)
run(fullfile(projRoot, "scripts", "init_params.m"));
trimState = trim_solver(params, params.U0, params.alt0);
commands.altitudeCmd = @(t) params.alt0 + 20*(t >= 1);
commands.headingCmd  = @(t) deg2rad(15)*(t >= 3);
controlFunc = autopilot(trimState, params, commands);
params.t_end = 15;
evalc("run(fullfile(projRoot, 'scripts', 'run_sim.m'))");

% Verify data dimensions
nPts = length(results.t);
assert(nPts > 100, "Too few data points: %d", nPts);
fprintf("PASS: Sim produced %d data points\n", nPts);

%% Test 4: Animation runs without error
fig = animate_flight(results, TimeScaling=100, Downsample=20);
assert(isa(fig, "matlab.ui.Figure"), "Expected figure handle");
fprintf("PASS: Animation created and played\n");
close(fig);

fprintf("\n--- All animation checks passed ---\n");

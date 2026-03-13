%% debug_monte_carlo.m - Validate wind gust model and Monte Carlo runner
% Test 1: Gust function returns correct-sized output
% Test 2: Gust statistics match expected sigma
% Test 3: Gust seed reproducibility
% Test 4: Small Monte Carlo run (N=5) completes without error
% Test 5: Autopilot maintains control under moderate gusts

clear trimState controlFunc results gustFunc mcResults;

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));
run(fullfile(projRoot, "scripts", "init_params.m"));

%% Test 1: Gust function output shape
fprintf("Test 1: Gust function output shape\n");
gustParams.intensity = 1.0;
gustParams.scaleLength = 100;
gustParams.seed = 42;
gustFunc = wind_gust(params, gustParams);

gust0 = gustFunc(0);
gust5 = gustFunc(5.0);
assert(isequal(size(gust0), [3, 1]), "Gust output must be 3x1");
assert(isequal(size(gust5), [3, 1]), "Gust output must be 3x1");
fprintf("  PASS: gustFunc returns [3x1] vector\n");

%% Test 2: Gust statistics
fprintf("\nTest 2: Gust statistics (sigma ≈ intensity)\n");
nSamples = round(params.t_end / params.dt);
gustSamples = zeros(3, nSamples);
for i = 1:nSamples
    gustSamples(:, i) = gustFunc((i-1)*params.dt);
end

for ax = 1:3
    axName = ["u", "v", "w"];
    sigma = std(gustSamples(ax, :));
    fprintf("  %s-axis: sigma = %.3f m/s (target: %.1f m/s)\n", ...
        axName(ax), sigma, gustParams.intensity);
end
% Allow 50% tolerance on sigma (statistical test with finite samples)
sigmaU = std(gustSamples(1, :));
assert(sigmaU > 0.3 && sigmaU < 2.0, ...
    "Gust sigma out of expected range: %.3f", sigmaU);
fprintf("  PASS: Gust statistics within expected range\n");

%% Test 3: Seed reproducibility
fprintf("\nTest 3: Seed reproducibility\n");
gust1 = wind_gust(params, gustParams);
gust2 = wind_gust(params, gustParams);
v1 = gust1(10.0);
v2 = gust2(10.0);
assert(isequal(v1, v2), "Same seed must produce identical gusts");
fprintf("  PASS: Same seed → identical gust output\n");

% Different seed → different output
gustParams2 = gustParams;
gustParams2.seed = 99;
gust3 = wind_gust(params, gustParams2);
v3 = gust3(10.0);
assert(~isequal(v1, v3), "Different seeds must produce different gusts");
fprintf("  PASS: Different seed → different gust output\n");

%% Test 4: Single sim with gusts
fprintf("\nTest 4: Single simulation with gusts (sigma=1.0 m/s)\n");
clear trimState controlFunc results gustFunc;
run(fullfile(projRoot, "scripts", "init_params.m"));

trimState = trim_solver(params, params.U0, params.alt0);
commands.altitudeCmd = params.alt0;
commands.headingCmd  = 0;
controlFunc = autopilot(trimState, params, commands);

gustParams.intensity = 1.0;
gustParams.scaleLength = 100;
gustParams.seed = 42;
params.t_end = 30;
gustFunc = wind_gust(params, gustParams);

run(fullfile(projRoot, "scripts", "run_sim.m"));

altError = max(abs(results.altitude - params.alt0));
hdgError = max(abs(rad2deg(results.psi)));
spdError = max(abs(results.V - params.U0));
fprintf("  Max altitude error: %.2f m\n", altError);
fprintf("  Max heading error:  %.2f deg\n", hdgError);
fprintf("  Max airspeed error: %.2f m/s\n", spdError);

assert(altError < 20, "Altitude error too large under 1.0 m/s gusts: %.1f m", altError);
assert(hdgError < 10, "Heading error too large under 1.0 m/s gusts: %.1f deg", hdgError);
assert(spdError < 5, "Airspeed error too large under 1.0 m/s gusts: %.1f m/s", spdError);
fprintf("  PASS: Autopilot maintains control under moderate gusts\n");

%% Test 5: Mini Monte Carlo (N=5, 1 intensity)
fprintf("\nTest 5: Mini Monte Carlo (N=5, sigma=1.0 m/s)\n");
clear trimState controlFunc results gustFunc;
run(fullfile(projRoot, "scripts", "init_params.m"));

mcResults = monte_carlo(params, 5, 1.0);

meanAltRMS = mean(mcResults.altRMS);
meanHdgRMS = mean(mcResults.hdgRMS);
meanSpdRMS = mean(mcResults.spdRMS);
fprintf("  Mean alt RMS: %.2f m\n", meanAltRMS);
fprintf("  Mean hdg RMS: %.2f deg\n", meanHdgRMS);
fprintf("  Mean spd RMS: %.2f m/s\n", meanSpdRMS);

assert(meanAltRMS < 10, "Mean altitude RMS too large: %.2f m", meanAltRMS);
fprintf("  PASS: Mini Monte Carlo completed successfully\n");

fprintf("\n--- All Monte Carlo checks passed ---\n");

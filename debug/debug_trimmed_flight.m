%% debug_trimmed_flight.m - Validate steady-state trimmed flight
% Runs simulation from trim and checks that states stay constant.

clear trimState controlFunc results;
projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));
run(fullfile(projRoot, "scripts", "init_params.m"));
params.t_end = 30.0;

%% Run trimmed simulation (run_sim now auto-trims)
run(fullfile(projRoot, "scripts", "run_sim.m"));

%% Check pitch drift
thetaDeg = rad2deg(results.theta);
pitchDrift = max(thetaDeg) - min(thetaDeg);
fprintf("\nPitch drift over %.0fs: %.4f deg\n", params.t_end, pitchDrift);

%% Check altitude drift
altDrift = max(results.altitude) - min(results.altitude);
fprintf("Altitude drift over %.0fs: %.2f m\n", params.t_end, altDrift);

%% Check airspeed drift
vDrift = max(results.V) - min(results.V);
fprintf("Airspeed drift over %.0fs: %.4f m/s\n", params.t_end, vDrift);

%% Check roll/yaw (should be zero throughout)
phiMax = max(abs(rad2deg(results.phi)));
psiMax = max(abs(rad2deg(results.psi)));
fprintf("Max roll: %.4f deg, Max yaw: %.4f deg\n", phiMax, psiMax);

%% Assertions
assert(pitchDrift < 0.1, "Pitch drift > 0.1 deg  - trim not holding");
assert(altDrift < 2.0, "Altitude drift > 2m  - trim not holding");
assert(vDrift < 0.5, "Airspeed drift > 0.5 m/s  - trim not holding");
assert(phiMax < 0.01, "Unexpected roll");
assert(psiMax < 0.01, "Unexpected yaw");

fprintf("\n--- Trimmed flight steady-state validated ---\n");

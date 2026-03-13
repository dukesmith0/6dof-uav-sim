%% debug_elevator_step.m - Elevator step response validation
% Starts from trim, applies elevator step at t=2s, checks pitch response.

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));
run(fullfile(projRoot, "scripts", "init_params.m"));

%% Compute trim
trim = trim_solver(params, params.U0, params.alt0);

%% Set initial conditions from trim
params.theta0 = trim.alpha;
params.q0_quat = eul2quat([0, trim.alpha, 0])';
params.t_end = 10.0;

%% Control function: trim + elevator step at t=2s
elevatorStep = deg2rad(2);  % +2-deg elevator = nose-down (Cmde < 0)
controlFunc = @(t, state) struct( ...
    "de", trim.de + (t >= 2)*elevatorStep, ...
    "da", 0, ...
    "dr", 0, ...
    "thrust", trim.thrust);

%% Run simulation
run(fullfile(projRoot, "scripts", "run_sim.m"));

%% Validate response
% Before step (t<2s): pitch should be roughly constant
idxPreStep = results.t < 1.5;
thetaPreStep = results.theta(idxPreStep);
thetaDrift = max(thetaPreStep) - min(thetaPreStep);
fprintf("\nPre-step pitch drift: %.4f deg (should be small)\n", rad2deg(thetaDrift));

% After step: pitch rate should go negative (positive de = nose down since Cmde < 0)
idxPostStep = results.t > 2.0 & results.t < 3.0;
qPostStep = results.q(idxPostStep);
fprintf("Post-step pitch rate: mean=%.3f deg/s (should be negative for nose-down elevator)\n", ...
    rad2deg(mean(qPostStep)));
assert(mean(qPostStep) < 0, "Positive elevator step should produce negative pitch rate (Cmde < 0)");

% Pitch angle should decrease after step
idxLate = results.t > 4.0 & results.t < 6.0;
thetaLate = mean(results.theta(idxLate));
thetaInit = mean(results.theta(idxPreStep));
fprintf("Pitch change: %.3f deg -> %.3f deg (delta = %.3f deg)\n", ...
    rad2deg(thetaInit), rad2deg(thetaLate), rad2deg(thetaLate - thetaInit));
assert(thetaLate < thetaInit, "Pitch should decrease after nose-down elevator");

% Airspeed and altitude should show short-period + phugoid oscillation
fprintf("Final: V=%.1f m/s, alt=%.1f m\n", results.V(end), results.altitude(end));

fprintf("\n--- Elevator step response validated ---\n");

%% Plot response
figure("Name", "Elevator Step Response");
subplot(4, 1, 1);
plot(results.t, rad2deg(results.theta));
ylabel("\theta [deg]"); grid on;
title("Elevator Step Response (+2 deg at t=2s)");
xline(2, "--r", "Step");

subplot(4, 1, 2);
plot(results.t, rad2deg(results.q));
ylabel("q [deg/s]"); grid on;

subplot(4, 1, 3);
plot(results.t, results.V);
ylabel("V [m/s]"); grid on;

subplot(4, 1, 4);
plot(results.t, results.altitude);
ylabel("Altitude [m]"); xlabel("Time [s]"); grid on;

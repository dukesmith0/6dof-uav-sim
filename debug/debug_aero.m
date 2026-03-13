%% debug_aero.m - Headless debug script for aeroForcesAndMoments
% Validates aerodynamic force/moment computation.

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));
run(fullfile(projRoot, "scripts", "init_params.m"));

%% Test 1: Straight and level at trim-like conditions
clear state controls;
state.u = params.U0;
state.v = 0;
state.w = params.U0*tan(deg2rad(2.7));  % small alpha
state.p = 0;
state.q = 0;
state.r = 0;
state.altitude = params.alt0;

controls.de = 0;
controls.da = 0;
controls.dr = 0;

[F, M] = aeroForcesAndMoments(state, controls, params);
fprintf("Trim-like condition:\n");
fprintf("  Forces: [%.3f, %.3f, %.3f] N\n", F);
fprintf("  Moments: [%.5f, %.5f, %.5f] N*m\n", M);

% Lift should be roughly m*g for trim
alpha = atan2(state.w, state.u);
V = sqrt(state.u^2 + state.w^2);
qBar = 0.5*1.225*V^2;
CL = params.CL0 + params.CLa*alpha;
lift = qBar*params.S*CL;
fprintf("  Estimated lift = %.2f N (weight = %.2f N)\n", lift, params.m*params.g);

%% Test 2: Zero airspeed should return zeros
stateZero.u = 0; stateZero.v = 0; stateZero.w = 0;
stateZero.p = 0; stateZero.q = 0; stateZero.r = 0;
stateZero.altitude = 100;
[F, M] = aeroForcesAndMoments(stateZero, controls, params);
assert(norm(F) < 1e-10, "Zero airspeed: forces should be zero");
assert(norm(M) < 1e-10, "Zero airspeed: moments should be zero");
fprintf("Zero airspeed: forces and moments are zero (OK)\n");

%% Test 3: Elevator step should produce negative pitching moment (nose down for positive de)
controls.de = deg2rad(5);
[~, M] = aeroForcesAndMoments(state, controls, params);
fprintf("Elevator +5 deg: M_pitch = %.5f N*m (Cmde=%.3f, should be negative)\n", ...
    M(2), params.Cmde);
assert(M(2) < 0, "Positive elevator should produce negative (nose-down) pitching moment");

%% Test 4: Sideslip should produce restoring yaw moment (Cnb > 0)
stateSideslip = state;
stateSideslip.v = params.U0*sin(deg2rad(5));  % 5 deg sideslip
stateSideslip.u = params.U0*cos(deg2rad(5));
controlsNeutral.de = 0; controlsNeutral.da = 0; controlsNeutral.dr = 0;
[~, M] = aeroForcesAndMoments(stateSideslip, controlsNeutral, params);
fprintf("Sideslip +5 deg: M_yaw = %.5f N*m (Cnb=%.3f, should be positive)\n", ...
    M(3), params.Cnb);
assert(M(3) > 0, "Positive sideslip should produce positive yaw moment (weathervane)");

fprintf("\n--- All aero checks passed ---\n");

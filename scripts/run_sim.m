%% run_sim.m - Main 6-DOF UAV Flight Simulation Runner
% Integrates the full 6-DOF EOM with aerodynamics, gravity, and thrust.
% Uses RK4 fixed-step integration.
%
% Usage:
%   run_sim            % Uses default params and no control inputs
%   run_sim(params)    % Uses provided params struct
%   run_sim(params, controlFunc)  % Uses custom control function

%% Load parameters
projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));

if ~exist("params", "var")
    run(fullfile(projRoot, "scripts", "init_params.m"));
end

%% Compute trim (if not already provided)
if ~exist("trimState", "var")
    trimState = trim_solver(params, params.U0, params.alt0);
end

%% Build initial state vector [u v w p q r q0 q1 q2 q3 xN xE xD]
% Body velocities from trim airspeed and trim alpha
u0 = params.U0*cos(trimState.alpha);
w0 = params.U0*sin(trimState.alpha);
q0_quat = eul2quat([0, trimState.alpha, 0])';  % [w x y z]

state = [u0;                % u
         0;                 % v
         w0;                % w
         0;                 % p
         0;                 % q
         0;                 % r
         q0_quat;           % quaternion from trim alpha
         params.x0];        % NED position

%% Simulation setup
dt = params.dt;
tEnd = params.t_end;
nSteps = round(tEnd/dt);
t = (0:nSteps)*dt;

% Pre-allocate output arrays
stateHistory = zeros(13, nSteps + 1);
stateHistory(:, 1) = state;
controlHistory = zeros(4, nSteps + 1);  % [de, da, dr, thrust]
cmdHistory = zeros(3, nSteps + 1);     % [de_cmd, da_cmd, dr_cmd] pre-actuator

%% Default control function (hold trim controls)
if ~exist("controlFunc", "var")
    controlFunc = @(t, state) struct( ...
        "de", trimState.de, ...
        "da", 0, ...
        "dr", 0, ...
        "thrust", trimState.thrust);
end

%% Default gust function (no gusts)
if ~exist("gustFunc", "var")
    gustFunc = @(t) [0; 0; 0];
end

%% RK4 Integration loop
for k = 1:nSteps
    currentState = stateHistory(:, k);

    % Get control inputs
    controls = controlFunc(t(k), currentState);
    controlHistory(:, k) = [controls.de; controls.da; controls.dr; controls.thrust];
    if isfield(controls, "de_cmd")
        cmdHistory(:, k) = [controls.de_cmd; controls.da_cmd; controls.dr_cmd];
    else
        cmdHistory(:, k) = [controls.de; controls.da; controls.dr];
    end

    % Get gust velocities (held constant over RK4 sub-steps)
    gust = gustFunc(t(k));

    % RK4 stages
    k1 = dt*computeDerivative(currentState, controls, params, gust);
    k2 = dt*computeDerivative(currentState + 0.5*k1, controls, params, gust);
    k3 = dt*computeDerivative(currentState + 0.5*k2, controls, params, gust);
    k4 = dt*computeDerivative(currentState + k3, controls, params, gust);

    nextState = currentState + (k1 + 2*k2 + 2*k3 + k4)/6;

    % Normalize quaternion
    nextState(7:10) = nextState(7:10)/norm(nextState(7:10));

    stateHistory(:, k + 1) = nextState;
end

% Final control
controlHistory(:, end) = controlHistory(:, end - 1);
cmdHistory(:, end) = cmdHistory(:, end - 1);

%% Pack results
results.t = t;
results.state = stateHistory;
results.controls = controlHistory;
results.commands = cmdHistory;        % pre-actuator PID commands

% Extract commonly used quantities
results.u = stateHistory(1, :);
results.v = stateHistory(2, :);
results.w = stateHistory(3, :);
results.p = stateHistory(4, :);
results.q = stateHistory(5, :);
results.r = stateHistory(6, :);
results.quat = stateHistory(7:10, :);
results.xN = stateHistory(11, :);
results.xE = stateHistory(12, :);
results.xD = stateHistory(13, :);
results.altitude = -stateHistory(13, :);  % NED z is down, altitude is up

% Derived quantities
results.V = sqrt(stateHistory(1, :).^2 + stateHistory(2, :).^2 + stateHistory(3, :).^2);
results.alpha = atan2(stateHistory(3, :), stateHistory(1, :));
results.beta = asin(stateHistory(2, :)./max(results.V, 0.1));

% Euler angles from quaternion
nPts = length(t);
results.phi = zeros(1, nPts);
results.theta = zeros(1, nPts);
results.psi = zeros(1, nPts);
for i = 1:nPts
    [results.phi(i), results.theta(i), results.psi(i)] = ...
        quat2euler(stateHistory(7, i), stateHistory(8, i), ...
                   stateHistory(9, i), stateHistory(10, i));
end

fprintf("Simulation complete: %.1f s, %d steps\n", tEnd, nSteps);
fprintf("  Final altitude: %.1f m, airspeed: %.1f m/s\n", ...
    results.altitude(end), results.V(end));

%% Local functions

function xdot = computeDerivative(state, controls, params, gust)
% computeDerivative  Compute total state derivative for integration.

    quat = state(7:10);
    quat = quat/norm(quat);  % ensure normalized for force computation

    % Build state struct for aero
    aeroState.u = state(1) + gust(1);
    aeroState.v = state(2) + gust(2);
    aeroState.w = state(3) + gust(3);
    aeroState.p = state(4);
    aeroState.q = state(5);
    aeroState.r = state(6);
    aeroState.altitude = -state(13);  % NED z to altitude

    % Aerodynamic forces and moments
    [aeroForces, aeroMoments] = aeroForcesAndMoments(aeroState, controls, params);

    % Gravity force in body frame
    gravForce = gravityNed(params.m, quat, params.g);

    % Thrust in body frame (along body x-axis)
    thrustForce = [controls.thrust; 0; 0];

    % Total forces and moments
    totalForces = aeroForces + gravForce + thrustForce;
    totalMoments = aeroMoments;

    % EOM
    xdot = eom6dof(state, totalForces, totalMoments, params);

end

function [phi, theta, psi] = quat2euler(q0, q1, q2, q3)
% quat2euler  Convert quaternion to Euler angles (3-2-1 / ZYX).
%   q0=w, q1=x, q2=y, q3=z
%   Returns phi (roll), theta (pitch), psi (yaw) in radians.

    % Roll
    phi = atan2(2*(q0*q1 + q2*q3), 1 - 2*(q1^2 + q2^2));

    % Pitch (clamped to avoid asin domain error)
    sinTheta = 2*(q0*q2 - q3*q1);
    sinTheta = max(-1, min(1, sinTheta));
    theta = asin(sinTheta);

    % Yaw
    psi = atan2(2*(q0*q3 + q1*q2), 1 - 2*(q2^2 + q3^2));

end

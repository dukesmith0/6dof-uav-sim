function controlFunc = autopilot(trimState, params, commands)
% autopilot  Create cascaded PID autopilot control function.
%   controlFunc = autopilot(trimState, params, commands)
%
%   Returns a function handle controlFunc(t, state) compatible with run_sim.
%   Implements 7-loop cascaded PID: altitude → pitch → pitch rate (lon),
%   heading → roll → roll rate (lat), airspeed → thrust.
%
%   Inputs:
%       trimState - Trim solution from trim_solver
%       params    - Aircraft parameters
%       commands  - Struct with fields:
%           altitudeCmd  - Function handle @(t) or scalar [m]
%           headingCmd   - Function handle @(t) or scalar [rad]
%
%   Outputs:
%       controlFunc - Function handle @(t, state) returning controls struct

    arguments
        trimState (1,1) struct
        params    (1,1) struct
        commands  (1,1) struct
    end

    %% Normalize commands to @(t, stateVec) signature
    % Accepts: scalar, @(t), or @(t, stateVec)
    commands.altitudeCmd = normalizeCmd(commands.altitudeCmd);
    commands.headingCmd  = normalizeCmd(commands.headingCmd);

    %% PID gains  - tuned for this aircraft at V=18 m/s
    % Inner loops: pitch rate (q) and roll rate (p)
    gains.qRate.Kp = -0.8;
    gains.qRate.Ki = -0.3;
    gains.qRate.Kd = -0.02;
    gains.qRate.Ka = 2.0;
    gains.qRate.outputMin = -params.de_max;
    gains.qRate.outputMax = params.de_max;

    gains.pRate.Kp = -0.5;
    gains.pRate.Ki = -0.1;
    gains.pRate.Kd = -0.005;
    gains.pRate.Ka = 3.0;
    gains.pRate.outputMin = -params.da_max;
    gains.pRate.outputMax = params.da_max;

    % Mid loops: pitch attitude (theta) and roll attitude (phi)
    gains.pitch.Kp = 3.0;
    gains.pitch.Ki = 0.5;
    gains.pitch.Kd = 0.1;
    gains.pitch.Ka = 1.0;
    gains.pitch.outputMin = deg2rad(-20);   % q command limit [rad/s]
    gains.pitch.outputMax = deg2rad(20);

    gains.roll.Kp = 2.5;
    gains.roll.Ki = 0.2;
    gains.roll.Kd = 0.05;
    gains.roll.Ka = 1.0;
    gains.roll.outputMin = deg2rad(-15);    % p command limit [rad/s]
    gains.roll.outputMax = deg2rad(15);

    % Outer loops: altitude and heading
    gains.altitude.Kp = 0.05;
    gains.altitude.Ki = 0.01;
    gains.altitude.Kd = 0.08;
    gains.altitude.Ka = 0.5;
    gains.altitude.outputMin = deg2rad(-15);  % theta command limit [rad]
    gains.altitude.outputMax = deg2rad(15);

    gains.heading.Kp = 1.2;
    gains.heading.Ki = 0.1;
    gains.heading.Kd = 0.05;
    gains.heading.Ka = 0.5;
    gains.heading.outputMin = deg2rad(-25);   % phi command limit [rad]
    gains.heading.outputMax = deg2rad(25);

    % Speed hold: airspeed → thrust
    gains.speed.Kp = 0.8;
    gains.speed.Ki = 0.3;
    gains.speed.Kd = 0.0;
    gains.speed.Ka = 1.0;
    gains.speed.outputMin = params.T_idle - trimState.thrust;
    gains.speed.outputMax = params.T_max - trimState.thrust;

    %% Initialize PID states (prevMeasurement set to trim values)
    initState = struct("integral", 0, "prevError", 0, "prevMeasurement", 0, "prevOutput", 0);
    pidStates.qRate    = initState;
    pidStates.pRate    = initState;
    pidStates.pitch    = initState;
    pidStates.pitch.prevMeasurement = trimState.alpha;
    pidStates.roll     = initState;
    pidStates.altitude = initState;
    pidStates.altitude.prevMeasurement = params.alt0;
    pidStates.heading  = initState;
    pidStates.speed    = initState;
    pidStates.speed.prevMeasurement = trimState.V;

    %% Store trim values
    trimDe = trimState.de;
    trimThrust = trimState.thrust;
    trimTheta = trimState.alpha;  % at trim, theta ≈ alpha for level flight

    %% Command prefilter time constants [s]
    % Smooths step commands into gradual ramps (realistic for fixed-wing)
    tauAlt = 4.0;   % altitude command filter (~12s to reach 95% of step)
    tauHdg = 2.0;   % heading command filter (~6s to reach 95% of step)
    filteredAltCmd = params.alt0;
    filteredHdgCmd = 0;

    %% Actuator model  - first-order lag with rate limiting
    % Models servo dynamics: surfaces cannot move faster than maxRate [rad/s]
    % and respond with time constant tauActuator [s]
    tauActuator = 0.05;           % 50ms servo time constant
    maxRate = deg2rad(150);       % 150 deg/s max servo rate (typical small UAV)
    actDe = trimState.de;         % initialize at trim position
    actDa = 0;
    actDr = 0;

    %% Return closure
    controlFunc = @controlLoop;

    function controls = controlLoop(t, stateVec)
    % controlLoop  Cascaded PID control law (closure over gains and states).

        dt = params.dt;

        % Extract Euler angles from quaternion
        q0 = stateVec(7); q1 = stateVec(8);
        q2 = stateVec(9); q3 = stateVec(10);
        phi   = atan2(2*(q0*q1 + q2*q3), 1 - 2*(q1^2 + q2^2));
        sinTh = max(-1, min(1, 2*(q0*q2 - q3*q1)));
        theta = asin(sinTh);
        psi   = atan2(2*(q0*q3 + q1*q2), 1 - 2*(q2^2 + q3^2));

        % Body rates
        p = stateVec(4);
        q = stateVec(5);

        % Altitude (NED: z down, so altitude = -xD)
        altitude = -stateVec(13);

        % Get commanded values (filtered for gradual ramp-up)
        altCmdRaw = commands.altitudeCmd(t, stateVec);
        hdgCmdRaw = commands.headingCmd(t, stateVec);
        filteredAltCmd = filteredAltCmd + (altCmdRaw - filteredAltCmd)*dt/tauAlt;
        filteredHdgCmd = filteredHdgCmd + wrapToPi(hdgCmdRaw - filteredHdgCmd)*dt/tauHdg;

        %% Longitudinal cascade: altitude → theta → q → de
        % All loops use derivative-on-measurement to prevent kick
        altError = filteredAltCmd - altitude;
        [thetaCmd, pidStates.altitude] = pid_controller( ...
            altError, dt, gains.altitude, pidStates.altitude, altitude);
        thetaCmd = thetaCmd + trimTheta;  % add trim pitch offset

        pitchError = thetaCmd - theta;
        [qCmd, pidStates.pitch] = pid_controller( ...
            pitchError, dt, gains.pitch, pidStates.pitch, theta);

        qError = qCmd - q;
        [deCmd, pidStates.qRate] = pid_controller( ...
            qError, dt, gains.qRate, pidStates.qRate, q);
        de = trimDe + deCmd;
        de = max(-params.de_max, min(params.de_max, de));

        %% Lateral cascade: heading → phi → p → da
        hdgError = wrapToPi(filteredHdgCmd - psi);
        [phiCmd, pidStates.heading] = pid_controller( ...
            hdgError, dt, gains.heading, pidStates.heading, psi);

        rollError = phiCmd - phi;
        [pCmd, pidStates.roll] = pid_controller( ...
            rollError, dt, gains.roll, pidStates.roll, phi);

        pError = pCmd - p;
        [daCmd, pidStates.pRate] = pid_controller( ...
            pError, dt, gains.pRate, pidStates.pRate, p);
        da = max(-params.da_max, min(params.da_max, daCmd));

        %% Speed hold: airspeed → thrust
        airspeed = sqrt(stateVec(1)^2 + stateVec(2)^2 + stateVec(3)^2);
        speedError = trimState.V - airspeed;
        [thrustDelta, pidStates.speed] = pid_controller( ...
            speedError, dt, gains.speed, pidStates.speed, airspeed);
        thrust = trimThrust + thrustDelta;
        thrust = max(params.T_idle, min(params.T_max, thrust));

        %% Actuator dynamics  - rate-limited first-order lag
        actDe = actuate(actDe, de, dt);
        actDa = actuate(actDa, da, dt);
        actDr = actuate(actDr, 0, dt);

        %% Build output struct (post-actuator surface positions)
        controls.de     = actDe;
        controls.da     = actDa;
        controls.dr     = actDr;
        controls.thrust = thrust;

        % Pre-actuator PID commands (for diagnostics/plotting)
        controls.de_cmd = de;
        controls.da_cmd = da;
        controls.dr_cmd = 0;

    end

    function pos = actuate(pos, cmd, dt)
    % actuate  First-order servo with rate limiting.
        err = cmd - pos;
        rate = err / tauActuator;
        rate = max(-maxRate, min(maxRate, rate));
        pos = pos + rate * dt;
    end

end

function angle = wrapToPi(angle)
% wrapToPi  Wrap angle to [-pi, pi].
    angle = mod(angle + pi, 2*pi) - pi;
end

function cmdFunc = normalizeCmd(cmd)
% normalizeCmd  Convert scalar, @(t), or @(t,state) to uniform @(t,state).
    if ~isa(cmd, "function_handle")
        val = cmd;
        cmdFunc = @(~, ~) val;
    elseif nargin(cmd) == 1
        cmdFunc = @(t, ~) cmd(t);
    else
        cmdFunc = cmd;
    end
end

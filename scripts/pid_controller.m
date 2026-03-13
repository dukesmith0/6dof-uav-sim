function [output, pidState] = pid_controller(error, dt, gains, pidState, measurement)
% pid_controller  Discrete PID with anti-windup and derivative-on-measurement.
%   [output, pidState] = pid_controller(error, dt, gains, pidState)
%   [output, pidState] = pid_controller(error, dt, gains, pidState, measurement)
%
%   When measurement is provided, the derivative term acts on -measurement
%   instead of error, eliminating derivative kick on setpoint changes.
%
%   Inputs:
%       error       - Current error signal (setpoint - measurement)
%       dt          - Time step [s]
%       gains       - Struct: Kp, Ki, Kd, Ka, outputMin, outputMax
%       pidState    - Struct: integral, prevError, prevMeasurement, prevOutput
%       measurement - (optional) Current measurement for derivative-on-measurement
%
%   Outputs:
%       output   - Saturated control output
%       pidState - Updated state struct

    arguments
        error       (1,1) double
        dt          (1,1) double {mustBePositive}
        gains       (1,1) struct
        pidState    (1,1) struct
        measurement (1,1) double = NaN
    end

    % Proportional term
    P = gains.Kp*error;

    % Integral term (trapezoidal integration)
    pidState.integral = pidState.integral + gains.Ki*0.5*(error + pidState.prevError)*dt;

    % Derivative term
    if isnan(measurement)
        % Derivative on error (legacy behavior)
        D = gains.Kd*(error - pidState.prevError)/dt;
    else
        % Derivative on measurement (prevents setpoint kick)
        D = -gains.Kd*(measurement - pidState.prevMeasurement)/dt;
        pidState.prevMeasurement = measurement;
    end

    % Unsaturated output
    outputRaw = P + pidState.integral + D;

    % Saturate
    output = max(gains.outputMin, min(gains.outputMax, outputRaw));

    % Back-calculation anti-windup: correct integrator for saturation
    saturationError = output - outputRaw;
    pidState.integral = pidState.integral + gains.Ka*saturationError*dt;

    % Store for next step
    pidState.prevError = error;
    pidState.prevOutput = output;

end

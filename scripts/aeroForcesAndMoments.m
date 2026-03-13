function [forces, moments] = aeroForcesAndMoments(state, controls, params)
% aeroForcesAndMoments  Compute aerodynamic forces and moments in body frame.
%   [forces, moments] = aeroForcesAndMoments(state, controls, params)
%
%   Uses stability derivative model with full 6-DOF coupling.
%   Forces computed in wind frame, then rotated to body frame.
%
%   Inputs:
%       state    - Struct with fields: u, v, w, p, q, r, altitude
%       controls - Struct with fields: de (elevator), da (aileron), dr (rudder)
%       params   - Aircraft parameters struct from init_params
%
%   Outputs:
%       forces  - Aero forces in body frame [Fx; Fy; Fz] [N]
%       moments - Aero moments in body frame [L; M; N] [N*m]

    arguments
        state    (1,1) struct
        controls (1,1) struct
        params   (1,1) struct
    end

    % Extract state
    u = state.u;  % body x-velocity [m/s]
    v = state.v;  % body y-velocity [m/s]
    w = state.w;  % body z-velocity [m/s]
    p = state.p;  % roll rate [rad/s]
    q = state.q;  % pitch rate [rad/s]
    r = state.r;  % yaw rate [rad/s]

    % Airspeed, angle of attack, sideslip
    V = sqrt(u^2 + v^2 + w^2);
    if V < 0.1
        forces = [0; 0; 0];
        moments = [0; 0; 0];
        return
    end
    alpha = atan2(w, u);
    beta = asin(v/V);

    % Atmosphere at current altitude
    [rho, ~, ~, ~] = atmosphere(state.altitude);
    qBar = 0.5*rho*V^2;

    % Nondimensional rates
    pHat = p*params.b/(2*V);
    qHat = q*params.c_bar/(2*V);
    rHat = r*params.b/(2*V);

    % Extract control deflections
    de = controls.de;
    da = controls.da;
    dr = controls.dr;

    %% Longitudinal coefficients
    CL = params.CL0 + params.CLa*alpha + params.CLq*qHat + params.CLde*de;
    CD = params.CD0 + params.K*CL^2;
    Cm = params.Cm0 + params.Cma*alpha + params.Cmq*qHat + params.Cmde*de;

    %% Lateral-directional coefficients
    CY = params.CYb*beta + params.CYp*pHat + params.CYr*rHat ...
       + params.CYda*da + params.CYdr*dr;
    Cl = params.Clb*beta + params.Clp*pHat + params.Clr*rHat ...
       + params.Clda*da + params.Cldr*dr;
    Cn = params.Cnb*beta + params.Cnp*pHat + params.Cnr*rHat ...
       + params.Cnda*da + params.Cndr*dr;

    %% Forces in wind frame, rotate to body
    % Wind frame: -D along wind x, +Y side, -L along wind z (lift opposes weight)
    D = qBar*params.S*CD;
    Y = qBar*params.S*CY;
    L = qBar*params.S*CL;

    % Rotate from wind to body frame
    cosAlpha = cos(alpha);
    sinAlpha = sin(alpha);
    cosBeta = cos(beta);
    sinBeta = sin(beta);

    % Wind-to-body rotation
    Fx = -D*cosAlpha*cosBeta - Y*cosAlpha*sinBeta + L*sinAlpha;
    Fy = -D*sinBeta + Y*cosBeta;
    Fz = -D*sinAlpha*cosBeta - Y*sinAlpha*sinBeta - L*cosAlpha;

    forces = [Fx; Fy; Fz];

    %% Moments in body frame (directly from coefficients)
    moments = qBar*params.S*[params.b*Cl; params.c_bar*Cm; params.b*Cn];

end

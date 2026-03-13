function linModel = linearize(params, trimState)
% linearize  Extract linearized state-space model at a trim condition.
%   linModel = linearize(params, trimState)
%
%   Numerically perturbs the full nonlinear 6-DOF dynamics about the trim
%   point to build A (state) and B (control) Jacobian matrices.
%
%   Uses 9-state formulation: [u, v, w, p, q, r, phi, theta, psi]
%   (position states decouple for flat-earth and are omitted)
%
%   Control vector: [de, da, dr, thrust]
%
%   Inputs:
%       params    - Aircraft parameters struct
%       trimState - Trim state struct from trim_solver
%
%   Outputs:
%       linModel - Struct with fields:
%           A        - 9x9 state matrix
%           B        - 9x4 control matrix
%           Alon     - 4x4 longitudinal subset [u, w, q, theta]
%           Alat     - 5x5 lateral-directional subset [v, p, r, phi, psi]
%           stateNames    - Cell array of state names
%           controlNames  - Cell array of control names
%           lonIdx, latIdx - Index vectors for lon/lat partitioning

    arguments
        params    (1,1) struct
        trimState (1,1) struct
    end

    %% Trim reference values
    alpha0 = trimState.alpha;
    u0 = trimState.V*cos(alpha0);
    w0 = trimState.V*sin(alpha0);

    % Trim state: [u, v, w, p, q, r, phi, theta, psi]
    x0 = [u0; 0; w0; 0; 0; 0; 0; alpha0; 0];

    % Trim controls: [de, da, dr, thrust]
    u0_ctrl = [trimState.de; 0; 0; trimState.thrust];

    nStates = 9;
    nControls = 4;

    %% Build A matrix (state Jacobian)
    A = zeros(nStates, nStates);
    f0 = trimDerivative(x0, u0_ctrl, params, trimState);

    for j = 1:nStates
        dx = zeros(nStates, 1);
        dx(j) = perturbSize(x0(j), j);
        fp = trimDerivative(x0 + dx, u0_ctrl, params, trimState);
        A(:, j) = (fp - f0)/dx(j);
    end

    %% Build B matrix (control Jacobian)
    B = zeros(nStates, nControls);
    for j = 1:nControls
        du = zeros(nControls, 1);
        du(j) = perturbSize(u0_ctrl(j), j + nStates);
        fp = trimDerivative(x0, u0_ctrl + du, params, trimState);
        B(:, j) = (fp - f0)/du(j);
    end

    %% Partition into longitudinal and lateral
    % Longitudinal: u(1), w(3), q(5), theta(8)
    lonIdx = [1, 3, 5, 8];
    % Lateral-directional: v(2), p(4), r(6), phi(7), psi(9)
    latIdx = [2, 4, 6, 7, 9];

    Alon = A(lonIdx, lonIdx);
    Alat = A(latIdx, latIdx);

    %% Pack output
    linModel.A = A;
    linModel.B = B;
    linModel.Alon = Alon;
    linModel.Alat = Alat;
    linModel.lonIdx = lonIdx;
    linModel.latIdx = latIdx;
    linModel.stateNames = {"u", "v", "w", "p", "q", "r", "phi", "theta", "psi"};
    linModel.controlNames = {"de", "da", "dr", "thrust"};
    linModel.x0 = x0;
    linModel.u0 = u0_ctrl;
    linModel.trimState = trimState;

    fprintf("Linearized model at V=%.1f m/s, alt=%.0f m\n", ...
        trimState.V, trimState.altitude);
    fprintf("  A: %dx%d, B: %dx%d\n", size(A), size(B));
    fprintf("  Alon: %dx%d, Alat: %dx%d\n", size(Alon), size(Alat));

end

function dx = perturbSize(x0val, ~)
% perturbSize  Choose perturbation step for finite differencing.
%   Uses relative perturbation for large values, absolute for small.
    if abs(x0val) > 1e-4
        dx = 1e-6*abs(x0val);
    else
        dx = 1e-6;
    end
end

function xdot = trimDerivative(x, u_ctrl, params, trimState)
% trimDerivative  Compute 9-state derivative at given state and controls.
%   Maps the 9-state Euler-angle formulation through the full nonlinear
%   aero + gravity + thrust model.
%
%   State: x = [u, v, w, p, q, r, phi, theta, psi]
%   Controls: u_ctrl = [de, da, dr, thrust]

    u = x(1); v = x(2); w = x(3);
    p = x(4); q = x(5); r = x(6);
    phi = x(7); theta = x(8); psi = x(9);

    de = u_ctrl(1); da = u_ctrl(2); dr = u_ctrl(3); T = u_ctrl(4);

    %% Aerodynamic forces and moments
    aeroState.u = u;
    aeroState.v = v;
    aeroState.w = w;
    aeroState.p = p;
    aeroState.q = q;
    aeroState.r = r;
    aeroState.altitude = trimState.altitude;

    controls.de = de;
    controls.da = da;
    controls.dr = dr;

    [aeroForces, aeroMoments] = aeroForcesAndMoments(aeroState, controls, params);

    %% Gravity in body frame (from Euler angles)
    sinPhi = sin(phi); cosPhi = cos(phi);
    sinTheta = sin(theta); cosTheta = cos(theta);

    gravForce = params.m*params.g*[-sinTheta; sinPhi*cosTheta; cosPhi*cosTheta];

    %% Thrust along body x-axis
    thrustForce = [T; 0; 0];

    %% Total forces and moments
    totalForces = aeroForces + gravForce + thrustForce;
    totalMoments = aeroMoments;

    m = params.m;
    I = params.I;

    %% Translational EOM (body frame)
    du = totalForces(1)/m + r*v - q*w;
    dv = totalForces(2)/m - r*u + p*w;
    dw = totalForces(3)/m + q*u - p*v;

    %% Rotational EOM
    omega = [p; q; r];
    omegaDot = I\(totalMoments - cross(omega, I*omega));
    dp = omegaDot(1);
    dq = omegaDot(2);
    dr_dot = omegaDot(3);

    %% Euler angle kinematics
    dphi = p + (q*sinPhi + r*cosPhi)*tan(theta);
    dtheta = q*cosPhi - r*sinPhi;
    dpsi = (q*sinPhi + r*cosPhi)/cosTheta;

    xdot = [du; dv; dw; dp; dq; dr_dot; dphi; dtheta; dpsi];

end

%% init_params.m - Aircraft Parameters for 6-DOF UAV Simulator
% Loads all aircraft geometry, mass properties, aerodynamic derivatives,
% and initial conditions into the workspace.
%
% Reference aircraft: Generic small fixed-wing UAV
% Stability derivatives scaled from Cessna 172 data
% Sources:
%   [1] Nelson, R.C. "Flight Stability and Automatic Control", 2nd Ed, 1998
%       Table B.1 (Cessna 172), Chapters 3-5
%   [2] Stevens, B.L. & Lewis, F.L. "Aircraft Control and Simulation", 3rd Ed
%       Appendix A

%% Physical Constants
params.g = 9.80665;           % [m/s^2] gravitational acceleration

%% Aircraft Geometry
params.S     = 0.55;          % [m^2]   wing reference area
params.b     = 2.90;          % [m]     wingspan
params.c_bar = 0.19;          % [m]     mean aerodynamic chord
params.AR    = params.b^2 / params.S;  % aspect ratio

%% Mass Properties
params.m     = 4.5;           % [kg]    total mass
params.Ixx   = 0.824;         % [kg*m^2] roll inertia
params.Iyy   = 1.135;         % [kg*m^2] pitch inertia
params.Izz   = 1.759;         % [kg*m^2] yaw inertia
params.Ixz   = 0.120;         % [kg*m^2] product of inertia
params.Ixy   = 0.0;           % [kg*m^2] (symmetric aircraft)
params.Iyz   = 0.0;           % [kg*m^2] (symmetric aircraft)

% Inertia tensor
params.I = [params.Ixx, -params.Ixy, -params.Ixz;
           -params.Ixy,  params.Iyy, -params.Iyz;
           -params.Ixz, -params.Iyz,  params.Izz];

%% Reference Flight Condition (for nondimensional derivatives)
params.U0       = 18.0;       % [m/s]   trim airspeed
params.alt0     = 100.0;      % [m]     trim altitude (AGL)
params.rho0     = 1.225;      % [kg/m^3] sea-level density (ISA)
params.q_bar0   = 0.5 * params.rho0 * params.U0^2;  % [Pa] dynamic pressure

%% Longitudinal Aerodynamic Derivatives (body axes)
% Source: Nelson [1], Table B.1, scaled for UAV geometry
% Nondimensional; referenced to params.S, params.c_bar, params.q_bar0

% Lift coefficients
params.CL0     =  0.28;       % zero-alpha lift coefficient
params.CLa     =  4.44;       % dCL/dalpha [1/rad]  - Nelson Table B.1
params.CLq     =  3.80;       % dCL/dq_hat [1/rad]  - Nelson Eq 3.65
params.CLde    =  0.355;      % dCL/d(delta_e) [1/rad]
params.CLa_dot =  1.70;       % dCL/d(alpha_dot_hat) [1/rad]

% Drag coefficients (parabolic drag polar)
params.CD0     =  0.036;      % zero-lift drag  - Nelson Table B.1
params.CDa     =  0.121;      % dCD/dalpha [1/rad]
params.K       =  1 / (pi * params.AR * 0.85);  % induced drag factor (e=0.85)

% Pitching moment coefficients
params.Cm0     =  0.045;      % zero-alpha pitching moment
params.Cma     = -0.613;      % dCm/dalpha [1/rad]  - Nelson Table B.1 (must be < 0 for stability)
params.Cmq     = -12.4;       % dCm/dq_hat [1/rad]  - Nelson Table B.1
params.Cmde    = -1.122;      % dCm/d(delta_e) [1/rad]  - Nelson Table B.1
params.Cma_dot = -7.27;       % dCm/d(alpha_dot_hat) [1/rad]

%% Lateral-Directional Aerodynamic Derivatives (body axes)
% Source: Nelson [1], Table B.1, scaled for UAV geometry

% Side force coefficients
params.CYb     = -0.31;       % dCY/dbeta [1/rad]
params.CYp     = -0.037;      % dCY/dp_hat [1/rad]
params.CYr     =  0.21;       % dCY/dr_hat [1/rad]
params.CYda    =  0.0;        % dCY/d(delta_a) [1/rad] (negligible)
params.CYdr    =  0.187;      % dCY/d(delta_r) [1/rad]

% Rolling moment coefficients
params.Clb     = -0.089;      % dCl/dbeta [1/rad]  - dihedral effect
params.Clp     = -0.47;       % dCl/dp_hat [1/rad]  - roll damping
params.Clr     =  0.096;      % dCl/dr_hat [1/rad]
params.Clda    = -0.178;      % dCl/d(delta_a) [1/rad]
params.Cldr    =  0.0147;     % dCl/d(delta_r) [1/rad]

% Yawing moment coefficients
params.Cnb     =  0.065;      % dCn/dbeta [1/rad]  - weathervane stability (must be > 0)
params.Cnp     = -0.030;      % dCn/dp_hat [1/rad]
params.Cnr     = -0.099;      % dCn/dr_hat [1/rad]  - yaw damping
params.Cnda    = -0.053;      % dCn/d(delta_a) [1/rad]  - adverse yaw
params.Cndr    = -0.0657;     % dCn/d(delta_r) [1/rad]

%% Control Surface Limits
params.de_max  = deg2rad(25);  % [rad] elevator deflection limit
params.da_max  = deg2rad(20);  % [rad] aileron deflection limit
params.dr_max  = deg2rad(25);  % [rad] rudder deflection limit
params.T_max   = 15.0;        % [N]   maximum thrust

%% Propulsion
params.T_idle  = 0.5;         % [N]   idle thrust
% Thrust acts along body x-axis through CG (no moment arm)

%% Initial Conditions (straight and level trim  - overridden by trim_solver)
params.x0      = [0; 0; -params.alt0];  % [m] NED position (z is negative up)
params.V0      = params.U0;              % [m/s] initial airspeed
params.phi0    = 0;                      % [rad] initial roll
params.theta0  = deg2rad(2.7);           % [rad] initial pitch (approx trim)
params.psi0    = 0;                      % [rad] initial heading

% Initial quaternion from Euler angles
params.q0_quat = eul2quat([params.psi0, params.theta0, params.phi0])';  % [w x y z]

% Initial body rates
params.p0      = 0;            % [rad/s] roll rate
params.q0      = 0;            % [rad/s] pitch rate
params.r0      = 0;            % [rad/s] yaw rate

%% Simulation Parameters
params.dt      = 0.01;         % [s] integration time step
params.t_end   = 30.0;         % [s] simulation duration

%% Save to MAT file
proj_root = fileparts(fileparts(mfilename('fullpath')));
save(fullfile(proj_root, "data", "aircraft_params.mat"), "params");
fprintf("Aircraft parameters loaded: %s\n", "Generic Small UAV");
fprintf("  Mass: %.1f kg, Wingspan: %.2f m, Wing area: %.2f m^2\n", ...
    params.m, params.b, params.S);
fprintf("  Trim: V=%.1f m/s, alt=%.0f m\n", params.U0, params.alt0);

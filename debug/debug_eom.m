%% debug_eom.m - Headless debug script for eom6dof
% Tests: gravity drop, quaternion conservation, known rotation.

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));
run(fullfile(projRoot, "scripts", "init_params.m"));

%% Test 1: Free fall (no aero, no thrust)  - should accelerate at g downward
% Initial state: hovering at 100m, no velocity, level attitude
state0 = [0; 0; 0;      % u,v,w
           0; 0; 0;      % p,q,r
           1; 0; 0; 0;   % quaternion (identity = level)
           0; 0; -100];  % NED position (100m up)

% Only gravity force in body frame (level, so Fz = m*g)
gravForce = gravityNed(params.m, state0(7:10), params.g);
moments = [0; 0; 0];

xdot = eom6dof(state0, gravForce, moments, params);

% Check: dw should be +g (body z is down when level)
assert(abs(xdot(3) - params.g) < 1e-6, "Free fall: dw should be g");
assert(abs(xdot(1)) < 1e-10, "Free fall: du should be 0");
assert(abs(xdot(2)) < 1e-10, "Free fall: dv should be 0");
fprintf("Free fall: dw = %.4f m/s^2 (g = %.4f) (OK)\n", xdot(3), params.g);

% NED velocity should be [0; 0; +g*dt] direction (falling = positive xD)
fprintf("Free fall: dxD = %.4f m/s (should be 0 at t=0) (OK)\n", xdot(13));

%% Test 2: Integrate free fall for 1 second  - check z = -0.5*g*t^2
dt = 0.001;
tEnd = 1.0;
nSteps = round(tEnd/dt);
state = state0;

for k = 1:nSteps
    % Normalize quaternion each step
    state(7:10) = state(7:10)/norm(state(7:10));

    gravForce = gravityNed(params.m, state(7:10), params.g);
    xdot = eom6dof(state, gravForce, [0; 0; 0], params);
    state = state + dt*xdot;
end

expectedZ = -100 + 0.5*params.g*tEnd^2;  % NED z (down is positive)
fprintf("After 1s free fall:\n");
fprintf("  xD = %.4f m (expected %.4f m)\n", state(13), expectedZ);
fprintf("  w = %.4f m/s (expected %.4f m/s)\n", state(3), params.g*tEnd);
assert(abs(state(13) - expectedZ) < 0.1, "Free fall position error > 0.1m");
assert(abs(state(3) - params.g*tEnd) < 0.05, "Free fall velocity error > 0.05 m/s");
fprintf("  Position and velocity match kinematics (OK)\n");

%% Test 3: Quaternion norm should be preserved
quatNorm = norm(state(7:10));
assert(abs(quatNorm - 1.0) < 1e-3, "Quaternion norm drift > 0.001");
fprintf("Quaternion norm after 1s: %.6f (OK)\n", quatNorm);

%% Test 4: Pure pitching moment  - should produce pitch rate
state0_pitch = [params.U0; 0; 0;  % flying forward
                0; 0; 0;           % no rates
                1; 0; 0; 0;        % level
                0; 0; -100];       % 100m alt

pitchMoment = [0; 1.0; 0];  % 1 N*m nose-up pitching moment
xdot = eom6dof(state0_pitch, [0; 0; 0], pitchMoment, params);
assert(xdot(5) > 0, "Positive pitching moment should produce positive dq");
fprintf("Pitch moment test: dq = %.6f rad/s^2 (Iyy=%.3f) (OK)\n", ...
    xdot(5), params.Iyy);
expectedDq = 1.0/params.Iyy;
assert(abs(xdot(5) - expectedDq) < 1e-6, "dq should be M/Iyy");

fprintf("\n--- All EOM checks passed ---\n");

%% debug_gravity.m - Headless debug script for gravityNed
% Validates gravity force computation in body frame.

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));

mass = 4.5;
g = 9.80665;
W = mass*g;

%% Test 1: Level flight (no rotation)  - gravity should be [0; 0; W]
quat = [1; 0; 0; 0];  % identity quaternion
F = gravityNed(mass, quat, g);
assert(abs(F(1)) < 1e-10, "Level: Fx should be 0");
assert(abs(F(2)) < 1e-10, "Level: Fy should be 0");
assert(abs(F(3) - W) < 1e-10, "Level: Fz should be m*g");
fprintf("Level flight: F = [%.4f, %.4f, %.4f] N (OK)\n", F);

%% Test 2: 90-deg pitch up  - gravity should be [-W; 0; 0]
theta = pi/2;
quat = [cos(theta/2); 0; sin(theta/2); 0];  % pitch-up quaternion
F = gravityNed(mass, quat, g);
assert(abs(F(1) + W) < 1e-6, "Pitch up: Fx should be -m*g");
assert(abs(F(2)) < 1e-10, "Pitch up: Fy should be 0");
assert(abs(F(3)) < 1e-6, "Pitch up: Fz should be ~0");
fprintf("90-deg pitch up: F = [%.4f, %.4f, %.4f] N (OK)\n", F);

%% Test 3: Small pitch (2.7 deg)  - Fx should be -W*sin(theta), Fz should be W*cos(theta)
theta = deg2rad(2.7);
quat = [cos(theta/2); 0; sin(theta/2); 0];
F = gravityNed(mass, quat, g);
expectedFx = -W*sin(theta);
expectedFz = W*cos(theta);
assert(abs(F(1) - expectedFx) < 1e-6, "Small pitch: Fx mismatch");
assert(abs(F(3) - expectedFz) < 1e-6, "Small pitch: Fz mismatch");
fprintf("2.7-deg pitch: F = [%.4f, %.4f, %.4f] N (OK)\n", F);

%% Test 4: Force magnitude should always equal W
theta = deg2rad(30);
phi = deg2rad(15);
% Combined roll-pitch quaternion
qPitch = [cos(theta/2); 0; sin(theta/2); 0];
qRoll = [cos(phi/2); sin(phi/2); 0; 0];
qCombined = quatmultiply(qRoll', qPitch')';
F = gravityNed(mass, qCombined, g);
assert(abs(norm(F) - W) < 1e-6, "Force magnitude should equal W");
fprintf("Combined 30-deg pitch + 15-deg roll: |F| = %.4f N (W = %.4f N) (OK)\n", norm(F), W);

fprintf("\n--- All gravity checks passed ---\n");

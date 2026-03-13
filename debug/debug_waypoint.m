%% debug_waypoint.m - Validate waypoint guidance system
% Tests: waypoint_guidance creates valid commands, aircraft reaches waypoints,
%        loiter orbit engages at final waypoint.

clear trimState controlFunc results;

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));
run(fullfile(projRoot, "scripts", "init_params.m"));

%% Test 1: Single waypoint  - fly to and loiter
fprintf("=== Test 1: Single waypoint ===\n");
clear trimState controlFunc results;
trimState = trim_solver(params, params.U0, params.alt0);

waypoints = [400 0 120];
commands = waypoint_guidance(waypoints, ArrivalRadius=30, LoiterRadius=80);
controlFunc = autopilot(trimState, params, commands);
params.t_end = 60;
evalc("run(fullfile(projRoot, 'scripts', 'run_sim.m'))");

info = commands.waypointInfo();
assert(info.loitering, "Should be loitering after reaching single waypoint");

minDist = min(sqrt((results.xN - waypoints(1)).^2 + (results.xE - waypoints(2)).^2));
assert(minDist < 30, "Should pass within 30m of waypoint, got %.1fm", minDist);
fprintf("PASS: Single waypoint reached (%.1fm), loitering\n", minDist);

%% Test 2: Multi-waypoint sequence
fprintf("\n=== Test 2: Multi-waypoint sequence ===\n");
clear trimState controlFunc results;
trimState = trim_solver(params, params.U0, params.alt0);

waypoints = [
    300  200  110;
    300  600  120;
    600  600  100;
];
commands = waypoint_guidance(waypoints, ArrivalRadius=40, LoiterRadius=100);
controlFunc = autopilot(trimState, params, commands);
params.t_end = 200;
evalc("run(fullfile(projRoot, 'scripts', 'run_sim.m'))");

info = commands.waypointInfo();
assert(info.loitering, "Should be loitering at final waypoint");
assert(info.waypointIndex == 3, "Should have reached all 3 waypoints");

for i = 1:size(waypoints,1)
    dists = sqrt((results.xN - waypoints(i,1)).^2 + (results.xE - waypoints(i,2)).^2);
    minD = min(dists);
    assert(minD < 40, "WP%d: closest approach %.1fm exceeds 40m", i, minD);
    fprintf("PASS: WP%d reached (%.1fm closest)\n", i, minD);
end

%% Test 3: Altitude tracking across waypoints
fprintf("\n=== Test 3: Altitude at waypoints ===\n");
for i = 1:size(waypoints,1)
    dists = sqrt((results.xN - waypoints(i,1)).^2 + (results.xE - waypoints(i,2)).^2);
    [~, closeIdx] = min(dists);
    altAtWP = results.altitude(closeIdx);
    altError = abs(altAtWP - waypoints(i,3));
    fprintf("WP%d: alt=%.1fm (target %.0fm, error %.1fm)\n", ...
        i, altAtWP, waypoints(i,3), altError);
    assert(altError < 15, "WP%d altitude error %.1fm exceeds 15m", i, altError);
end
fprintf("PASS: Altitude tracking within tolerance\n");

%% Test 4: Loiter orbit radius
fprintf("\n=== Test 4: Loiter orbit ===\n");
% Check last 30s of flight (should be loitering)
loiterIdx = results.t > (params.t_end - 30);
loiterN = results.xN(loiterIdx);
loiterE = results.xE(loiterIdx);
wpN = waypoints(end,1);
wpE = waypoints(end,2);
loiterDists = sqrt((loiterN - wpN).^2 + (loiterE - wpE).^2);
meanRadius = mean(loiterDists);
fprintf("Loiter radius: mean=%.0fm (target 100m), std=%.1fm\n", ...
    meanRadius, std(loiterDists));
assert(meanRadius > 40, "Loiter radius too small: %.0fm", meanRadius);
assert(meanRadius < 200, "Loiter radius too large: %.0fm", meanRadius);
fprintf("PASS: Loiter orbit within bounds\n");

fprintf("\n--- All waypoint guidance checks passed ---\n");

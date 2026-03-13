%% demo_maneuvers.m - Demonstration of autopilot maneuvers
% Runs and plots three autopilot scenarios:
%   1. Altitude step (+50m climb)
%   2. Heading change (+30 deg)
%   3. Combined maneuver with wind gusts
%
% Produces presentation-quality figures for portfolio/reports.

clear trimState controlFunc results gustFunc;

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));
run(fullfile(projRoot, "scripts", "init_params.m"));

lineW = 1.5;
fontSize = 11;
titleSize = 13;
figColor = get(groot, 'defaultFigureColor');
blue = [0 0.4470 0.7410];
red = [0.8500 0.3250 0.0980];
green = [0.4660 0.6740 0.1880];
purple = [0.4940 0.1840 0.5560];

%% Scenario 1: Altitude step +50m
fprintf("=== Scenario 1: Altitude Step +50m ===\n");
clear trimState controlFunc results;
run(fullfile(projRoot, "scripts", "init_params.m"));
trimState = trim_solver(params, params.U0, params.alt0);

stepTime = 2;
commands.altitudeCmd = @(t) params.alt0 + 50*(t >= stepTime);
commands.headingCmd  = 0;
controlFunc = autopilot(trimState, params, commands);
params.t_end = 120;

run(fullfile(projRoot, "scripts", "run_sim.m"));
res1 = results;

%% Scenario 2: Heading change +30 deg
fprintf("\n=== Scenario 2: Heading Change +30 deg ===\n");
clear trimState controlFunc results;
run(fullfile(projRoot, "scripts", "init_params.m"));
trimState = trim_solver(params, params.U0, params.alt0);

stepTime = 2;
commands.altitudeCmd = params.alt0;
commands.headingCmd  = @(t) deg2rad(30)*(t >= stepTime);
controlFunc = autopilot(trimState, params, commands);
params.t_end = 60;

run(fullfile(projRoot, "scripts", "run_sim.m"));
res2 = results;

%% Scenario 3: Combined maneuver with gusts
fprintf("\n=== Scenario 3: Combined Maneuver + Gusts ===\n");
clear trimState controlFunc results gustFunc;
run(fullfile(projRoot, "scripts", "init_params.m"));
trimState = trim_solver(params, params.U0, params.alt0);

commands.altitudeCmd = @(t) params.alt0 + 30*(t >= 5);
commands.headingCmd  = @(t) deg2rad(20)*(t >= 10);
controlFunc = autopilot(trimState, params, commands);
params.t_end = 90;

gustParams.intensity = 1.5;
gustParams.scaleLength = 100;
gustParams.seed = 42;
gustFunc = wind_gust(params, gustParams);

run(fullfile(projRoot, "scripts", "run_sim.m"));
res3 = results;

%% Figure 1: Altitude Step Response
fig1 = figure("Name", "Altitude Step Response", "Color", figColor, "Position", [50 50 900 700]);

subplot(3, 1, 1);
plot(res1.t, res1.altitude, "Color", blue, "LineWidth", lineW); hold on;
yline(150, "k--", "Cmd: 150m", "LineWidth", 1, "LabelHorizontalAlignment", "left");
ylabel("Altitude [m]", "FontSize", fontSize); grid on;
title("Altitude Step: +50m Climb", "FontSize", titleSize, "FontWeight", "bold");
set(gca, "FontSize", fontSize);

subplot(3, 1, 2);
plot(res1.t, res1.V, "Color", green, "LineWidth", lineW);
ylabel("Airspeed [m/s]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

subplot(3, 1, 3);
plot(res1.t, rad2deg(res1.controls(1, :)), "Color", red, "LineWidth", lineW); hold on;
plot(res1.t, res1.controls(4, :), "Color", purple, "LineWidth", lineW);
legend("\delta_e", "Thrust [N]", "FontSize", fontSize-1, "Location", "east");
ylabel("Controls", "FontSize", fontSize); xlabel("Time [s]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

%% Figure 2: Heading Change
fig2 = figure("Name", "Heading Change", "Color", figColor, "Position", [100 100 900 700]);

subplot(3, 1, 1);
plot(res2.t, rad2deg(res2.psi), "Color", purple, "LineWidth", lineW); hold on;
yline(30, "k--", "Cmd: 30°", "LineWidth", 1, "LabelHorizontalAlignment", "left");
ylabel("Heading [deg]", "FontSize", fontSize); grid on;
title("Heading Change: +30°", "FontSize", titleSize, "FontWeight", "bold");
set(gca, "FontSize", fontSize);

subplot(3, 1, 2);
plot(res2.t, rad2deg(res2.phi), "Color", red, "LineWidth", lineW); hold on;
plot(res2.t, res2.altitude, "Color", blue, "LineWidth", lineW);
legend("Roll [deg]", "Altitude [m]", "FontSize", fontSize-1, "Location", "east");
ylabel("State", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

subplot(3, 1, 3);
plot(res2.t, rad2deg(res2.controls(2, :)), "Color", red, "LineWidth", lineW); hold on;
plot(res2.t, rad2deg(res2.controls(1, :)), "Color", blue, "LineWidth", lineW);
legend("\delta_a", "\delta_e", "FontSize", fontSize-1, "Location", "east");
ylabel("Controls [deg]", "FontSize", fontSize); xlabel("Time [s]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

%% Figure 3: Combined + Gusts
fig3 = figure("Name", "Combined Maneuver + Gusts", "Color", figColor, "Position", [150 150 900 800]);

subplot(4, 1, 1);
plot(res3.t, res3.altitude, "Color", blue, "LineWidth", lineW); hold on;
yline(130, "k--", "Cmd: 130m", "LineWidth", 1, "LabelHorizontalAlignment", "left");
ylabel("Altitude [m]", "FontSize", fontSize); grid on;
title("Combined Maneuver + Wind Gusts (σ=1.5 m/s)", "FontSize", titleSize, "FontWeight", "bold");
set(gca, "FontSize", fontSize);

subplot(4, 1, 2);
plot(res3.t, rad2deg(res3.psi), "Color", purple, "LineWidth", lineW); hold on;
yline(20, "k--", "Cmd: 20°", "LineWidth", 1, "LabelHorizontalAlignment", "left");
ylabel("Heading [deg]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

subplot(4, 1, 3);
plot(res3.t, res3.V, "Color", green, "LineWidth", lineW);
ylabel("Airspeed [m/s]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

subplot(4, 1, 4);
plot(res3.t, rad2deg(res3.controls(1, :)), "Color", blue, "LineWidth", lineW); hold on;
plot(res3.t, rad2deg(res3.controls(2, :)), "Color", red, "LineWidth", lineW);
plot(res3.t, res3.controls(4, :), "Color", green, "LineWidth", lineW);
legend("\delta_e [deg]", "\delta_a [deg]", "Thrust [N]", "FontSize", fontSize-1, "Location", "east");
ylabel("Controls", "FontSize", fontSize); xlabel("Time [s]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

%% Figure 4: 3D Trajectory (combined scenario)
fig4 = figure("Name", "3D Trajectory", "Color", figColor, "Position", [200 200 700 600]);
plot3(res3.xE, res3.xN, res3.altitude, "Color", blue, "LineWidth", 2);
hold on;
plot3(res3.xE(1), res3.xN(1), res3.altitude(1), "go", "MarkerSize", 10, "LineWidth", 2);
plot3(res3.xE(end), res3.xN(end), res3.altitude(end), "rs", "MarkerSize", 10, "LineWidth", 2);
legend("Trajectory", "Start", "End", "FontSize", fontSize, "Location", "best");
xlabel("East [m]", "FontSize", fontSize);
ylabel("North [m]", "FontSize", fontSize);
zlabel("Altitude [m]", "FontSize", fontSize);
title("3D Trajectory: Combined Maneuver + Gusts", "FontSize", titleSize, "FontWeight", "bold");
grid on; view(45, 30);
set(gca, "FontSize", fontSize);

%% Save results
resultsDir = fullfile(projRoot, "data", "results");
save(fullfile(resultsDir, "demo_results.mat"), "res1", "res2", "res3");
fprintf("\nDemo complete: 4 figures generated, results saved to data/results/.\n");

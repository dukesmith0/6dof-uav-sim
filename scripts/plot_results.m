%% plot_results.m - Visualize 6-DOF UAV Simulation Results
% Requires 'results' struct in workspace (from run_sim.m).
% Presentation-quality styling for portfolio/reports.

if ~exist("results", "var")
    error("plot_results:noData", "Run run_sim.m first to generate results.");
end

t = results.t;

% Style defaults
lineW = 1.5;
fontSize = 11;
titleSize = 13;
figColor = get(groot, 'defaultFigureColor');

%% Figure 1: Trajectory (NED)
fig1 = figure("Name", "Trajectory", "Color", figColor, "Position", [50 50 800 600]);

subplot(3, 1, 1);
plot(t, results.xN, "b-", "LineWidth", lineW);
ylabel("North [m]", "FontSize", fontSize); grid on;
title("NED Position", "FontSize", titleSize, "FontWeight", "bold");
set(gca, "FontSize", fontSize);

subplot(3, 1, 2);
plot(t, results.xE, "b-", "LineWidth", lineW);
ylabel("East [m]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

subplot(3, 1, 3);
plot(t, results.altitude, "b-", "LineWidth", lineW);
ylabel("Altitude [m]", "FontSize", fontSize); xlabel("Time [s]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

%% Figure 2: Airspeed and aero angles
fig2 = figure("Name", "Airspeed & Angles", "Color", figColor, "Position", [100 100 800 600]);

subplot(3, 1, 1);
plot(t, results.V, "b-", "LineWidth", lineW);
ylabel("Airspeed [m/s]", "FontSize", fontSize); grid on;
title("Airspeed and Aerodynamic Angles", "FontSize", titleSize, "FontWeight", "bold");
set(gca, "FontSize", fontSize);

subplot(3, 1, 2);
plot(t, rad2deg(results.alpha), "r-", "LineWidth", lineW);
ylabel("\alpha [deg]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

subplot(3, 1, 3);
plot(t, rad2deg(results.beta), "Color", [0.4660 0.6740 0.1880], "LineWidth", lineW);
ylabel("\beta [deg]", "FontSize", fontSize); xlabel("Time [s]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

%% Figure 3: Euler angles
fig3 = figure("Name", "Euler Angles", "Color", figColor, "Position", [150 150 800 600]);

subplot(3, 1, 1);
plot(t, rad2deg(results.phi), "Color", [0.8500 0.3250 0.0980], "LineWidth", lineW);
ylabel("\phi (Roll) [deg]", "FontSize", fontSize); grid on;
title("Euler Angles", "FontSize", titleSize, "FontWeight", "bold");
set(gca, "FontSize", fontSize);

subplot(3, 1, 2);
plot(t, rad2deg(results.theta), "Color", [0 0.4470 0.7410], "LineWidth", lineW);
ylabel("\theta (Pitch) [deg]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

subplot(3, 1, 3);
plot(t, rad2deg(results.psi), "Color", [0.4940 0.1840 0.5560], "LineWidth", lineW);
ylabel("\psi (Yaw) [deg]", "FontSize", fontSize); xlabel("Time [s]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

%% Figure 4: Body rates
fig4 = figure("Name", "Body Rates", "Color", figColor, "Position", [200 200 800 600]);

subplot(3, 1, 1);
plot(t, rad2deg(results.p), "Color", [0.8500 0.3250 0.0980], "LineWidth", lineW);
ylabel("p [deg/s]", "FontSize", fontSize); grid on;
title("Body Angular Rates", "FontSize", titleSize, "FontWeight", "bold");
set(gca, "FontSize", fontSize);

subplot(3, 1, 2);
plot(t, rad2deg(results.q), "Color", [0 0.4470 0.7410], "LineWidth", lineW);
ylabel("q [deg/s]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

subplot(3, 1, 3);
plot(t, rad2deg(results.r), "Color", [0.4940 0.1840 0.5560], "LineWidth", lineW);
ylabel("r [deg/s]", "FontSize", fontSize); xlabel("Time [s]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

%% Figure 5: Control inputs
fig5 = figure("Name", "Controls", "Color", figColor, "Position", [250 250 800 700]);

subplot(4, 1, 1);
plot(t, rad2deg(results.controls(1, :)), "b-", "LineWidth", lineW);
ylabel("\delta_e [deg]", "FontSize", fontSize); grid on;
title("Control Inputs", "FontSize", titleSize, "FontWeight", "bold");
set(gca, "FontSize", fontSize);

subplot(4, 1, 2);
plot(t, rad2deg(results.controls(2, :)), "Color", [0.8500 0.3250 0.0980], "LineWidth", lineW);
ylabel("\delta_a [deg]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

subplot(4, 1, 3);
plot(t, rad2deg(results.controls(3, :)), "Color", [0.4940 0.1840 0.5560], "LineWidth", lineW);
ylabel("\delta_r [deg]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

subplot(4, 1, 4);
plot(t, results.controls(4, :), "Color", [0.4660 0.6740 0.1880], "LineWidth", lineW);
ylabel("Thrust [N]", "FontSize", fontSize); xlabel("Time [s]", "FontSize", fontSize); grid on;
set(gca, "FontSize", fontSize);

fprintf("Plots generated: 5 figures (presentation quality)\n");

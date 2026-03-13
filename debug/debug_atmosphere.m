%% debug_atmosphere.m - Headless debug script for atmosphere function
% Validates ISA atmosphere against known reference values.

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));

%% Test sea level
[rho, P, T, a] = atmosphere(0);
assert(abs(T - 288.15) < 0.01, "Sea-level temperature wrong");
assert(abs(P - 101325) < 1, "Sea-level pressure wrong");
assert(abs(rho - 1.225) < 0.001, "Sea-level density wrong");
assert(abs(a - 340.3) < 0.5, "Sea-level speed of sound wrong");
fprintf("Sea level: T=%.2f K, P=%.0f Pa, rho=%.4f kg/m^3, a=%.1f m/s\n", T, P, rho, a);

%% Test 1000m (ISA reference: T=281.65 K, P=89874.6 Pa, rho=1.1117 kg/m^3)
[rho, P, T, a] = atmosphere(1000);
assert(abs(T - 281.65) < 0.01, "1000m temperature wrong");
assert(abs(P - 89874.6) < 10, "1000m pressure wrong");
assert(abs(rho - 1.1117) < 0.001, "1000m density wrong");
fprintf("1000m: T=%.2f K, P=%.1f Pa, rho=%.4f kg/m^3, a=%.1f m/s\n", T, P, rho, a);

%% Test 5000m (ISA reference: T=255.65 K, P=54019.9 Pa, rho=0.7361 kg/m^3)
[rho, P, T, a] = atmosphere(5000);
assert(abs(T - 255.65) < 0.01, "5000m temperature wrong");
assert(abs(P - 54019.9) < 50, "5000m pressure wrong");
assert(abs(rho - 0.7361) < 0.001, "5000m density wrong");
fprintf("5000m: T=%.2f K, P=%.1f Pa, rho=%.4f kg/m^3, a=%.1f m/s\n", T, P, rho, a);

%% Test vectorized input
altitudes = [0, 500, 1000, 5000, 10000];
[rhoVec, ~, ~, ~] = atmosphere(altitudes);
assert(length(rhoVec) == 5, "Vectorized output size mismatch");
assert(all(diff(rhoVec) < 0), "Density should decrease with altitude");
fprintf("Vectorized: density decreases monotonically (OK)\n");

%% Test clamping at negative altitude
[~, ~, T, ~] = atmosphere(-100);
assert(abs(T - 288.15) < 0.01, "Negative altitude should clamp to sea level");
fprintf("Negative altitude clamping: OK\n");

fprintf("\n--- All atmosphere checks passed ---\n");

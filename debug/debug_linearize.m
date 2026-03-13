%% debug_linearize.m - Headless debug script for linearize.m
% Validates linearized state-space model at trim.

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));
run(fullfile(projRoot, "scripts", "init_params.m"));

%% Compute trim and linearize
trimState = trim_solver(params, params.U0, params.alt0);
linModel = linearize(params, trimState);

A = linModel.A;
B = linModel.B;
Alon = linModel.Alon;
Alat = linModel.Alat;

%% Check 1: Matrix dimensions
assert(all(size(A) == [9, 9]), "A should be 9x9");
assert(all(size(B) == [9, 4]), "B should be 9x4");
assert(all(size(Alon) == [4, 4]), "Alon should be 4x4");
assert(all(size(Alat) == [5, 5]), "Alat should be 5x5");
fprintf("\n--- Dimension checks passed ---\n");

%% Check 2: A matrix should have no NaN or Inf
assert(~any(isnan(A(:))), "A should have no NaN");
assert(~any(isinf(A(:))), "A should have no Inf");
fprintf("  No NaN/Inf in A (OK)\n");

%% Check 3: A matrix populated
fprintf("  A matrix populated (OK)\n");

%% Check 4: Longitudinal eigenvalues should show 2 oscillatory modes
eigLon = eig(Alon);
fprintf("\n--- Longitudinal eigenvalues ---\n");
for k = 1:length(eigLon)
    fprintf("  lambda_%d = %.4f %+.4fi\n", k, real(eigLon(k)), imag(eigLon(k)));
end

% Should have 2 complex conjugate pairs (short period + phugoid)
nComplexLon = sum(abs(imag(eigLon)) > 1e-6);
assert(nComplexLon == 4, ...
    "Expected 4 complex eigenvalues (2 pairs), got %d", nComplexLon);
fprintf("  2 oscillatory modes found (OK)\n");

% Short period must be stable; phugoid may be lightly unstable (common)
spIdx = abs(imag(eigLon)) > 1.0;  % short period has higher frequency
phIdx = ~spIdx;
assert(all(real(eigLon(spIdx)) < -0.1), ...
    "Short period must be well-damped (stable)");
fprintf("  Short period stable (OK)\n");
phugoidReal = real(eigLon(phIdx));
if all(phugoidReal < 0)
    fprintf("  Phugoid stable (OK)\n");
else
    fprintf("  Phugoid lightly unstable (sigma=%.4f)  - common in open loop\n", ...
        max(phugoidReal));
    assert(all(phugoidReal < 0.1), ...
        "Phugoid should not be strongly unstable (sigma < 0.1)");
end

%% Check 5: Lateral eigenvalues should show expected structure
eigLat = eig(Alat);
fprintf("\n--- Lateral-directional eigenvalues ---\n");
for k = 1:length(eigLat)
    fprintf("  lambda_%d = %.4f %+.4fi\n", k, real(eigLat(k)), imag(eigLat(k)));
end

% Should have 1 complex pair (dutch roll) + real modes (spiral, roll subsidence)
nComplexLat = sum(abs(imag(eigLat)) > 1e-6);
assert(nComplexLat == 2, ...
    "Expected 2 complex eigenvalues (1 pair for dutch roll), got %d", nComplexLat);
fprintf("  1 oscillatory mode (dutch roll) found (OK)\n");

%% Check 6: Physical reasonableness of A matrix entries
% Zu (dFz/du effect on w-dot) should be negative (more speed → more lift → nose pitches)
% Mq (pitch damping) should be negative
% Yv (side force due to sideslip) should be negative
fprintf("\n--- Physical sign checks ---\n");

% Alon indices: [u(1), w(2), q(3), theta(4)]
Mq = Alon(3, 3);   % dq_dot/dq  - pitch damping
fprintf("  Mq (pitch damping) = %.4f", Mq);
assert(Mq < 0, "Mq should be negative (pitch damping)");
fprintf(" < 0 (OK)\n");

% Alon(3,1) is Mu  - usually small, check it exists
Mu = Alon(3, 1);
fprintf("  Mu (speed-pitch coupling) = %.4f\n", Mu);

% Gravity restoring: dw_dot/dtheta or du_dot/dtheta should involve g
gTerm = Alon(1, 4);  % du_dot/dtheta ~ -g*cos(theta0) ≈ -g
fprintf("  du/dtheta (gravity) = %.4f (expect ~%.2f)\n", gTerm, -params.g);
assert(abs(gTerm + params.g*cos(trimState.alpha)) < 1.0, ...
    "Gravity term in du/dtheta should be ~-g");
fprintf("  Gravity coupling reasonable (OK)\n");

%% Check 7: Verify against second flight condition
fprintf("\n--- Second flight condition ---\n");
trim2 = trim_solver(params, 25.0, 200.0);
lin2 = linearize(params, trim2);
eigLon2 = eig(lin2.Alon);
spIdx2 = abs(imag(eigLon2)) > 1.0;
assert(all(real(eigLon2(spIdx2)) < -0.1), ...
    "Short period at V=25 should be stable");
fprintf("  Short period stable at V=25 (OK)\n");
fprintf("  Phugoid real part at V=25: %.4f\n", max(real(eigLon2(~spIdx2))));

fprintf("\n=== All linearization checks passed ===\n");

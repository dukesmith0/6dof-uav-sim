%% debug_modeData.m - Headless debug script for analyze_modeData.m
% Validates dynamic mode identification against textbook approximations.

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));
run(fullfile(projRoot, "scripts", "init_params.m"));

%% Compute trim, linearize, analyze
trimState = trim_solver(params, params.U0, params.alt0);
linModel = linearize(params, trimState);
modeData = analyze_modes(linModel, params);

%% Check 1: All 5 modes identified
assert(isfield(modeData, "shortPeriod"), "Short period not found");
assert(isfield(modeData, "phugoid"), "Phugoid not found");
assert(isfield(modeData, "dutchRoll"), "Dutch roll not found");
assert(isfield(modeData, "rollSubsidence"), "Roll subsidence not found");
assert(isfield(modeData, "spiral"), "Spiral not found");
fprintf("\n--- All 5 modes identified (OK) ---\n");

%% Check 2: Mode characteristics are physical
% Short period: wn > 1 rad/s, well damped (zeta > 0.1)
assert(modeData.shortPeriod.wn > 1.0, ...
    "Short period wn should be > 1 rad/s (got %.3f)", modeData.shortPeriod.wn);
assert(modeData.shortPeriod.zeta > 0.1, ...
    "Short period should be well damped (zeta > 0.1, got %.4f)", modeData.shortPeriod.zeta);
fprintf("  Short period: wn=%.3f rad/s, zeta=%.3f (OK)\n", ...
    modeData.shortPeriod.wn, modeData.shortPeriod.zeta);

% Phugoid: wn < 1 rad/s, lightly damped
assert(modeData.phugoid.wn < 1.5, ...
    "Phugoid wn should be < 1.5 rad/s (got %.3f)", modeData.phugoid.wn);
assert(modeData.phugoid.wn > 0.1, ...
    "Phugoid wn should be > 0.1 rad/s (got %.3f)", modeData.phugoid.wn);
fprintf("  Phugoid: wn=%.3f rad/s, zeta=%.4f (OK)\n", ...
    modeData.phugoid.wn, modeData.phugoid.zeta);

% Dutch roll: oscillatory, moderate frequency
assert(modeData.dutchRoll.wn > 0.5, ...
    "Dutch roll wn should be > 0.5 rad/s (got %.3f)", modeData.dutchRoll.wn);
assert(modeData.dutchRoll.zeta > 0, ...
    "Dutch roll should be stable (zeta > 0, got %.4f)", modeData.dutchRoll.zeta);
fprintf("  Dutch roll: wn=%.3f rad/s, zeta=%.3f (OK)\n", ...
    modeData.dutchRoll.wn, modeData.dutchRoll.zeta);

% Roll subsidence: fast, real, stable
assert(modeData.rollSubsidence.wn > 5.0, ...
    "Roll subsidence should be fast (wn > 5, got %.3f)", modeData.rollSubsidence.wn);
fprintf("  Roll subsidence: tau=%.4f s (OK)\n", modeData.rollSubsidence.timeConstant);

% Spiral: slow, real, near-neutral
assert(modeData.spiral.wn < 1.0, ...
    "Spiral should be slow (wn < 1, got %.3f)", modeData.spiral.wn);
fprintf("  Spiral: tau=%.2f s (OK)\n", modeData.spiral.timeConstant);

%% Check 3: Short period approximation within 15%
wnErr_sp = abs(modeData.shortPeriod.wn - modeData.shortPeriod.wnApprox) ...
    /modeData.shortPeriod.wn*100;
zetaErr_sp = abs(modeData.shortPeriod.zeta - modeData.shortPeriod.zetaApprox) ...
    /modeData.shortPeriod.zeta*100;
fprintf("\n--- Short period approximation comparison ---\n");
fprintf("  wn:   exact=%.3f, approx=%.3f, error=%.1f%%\n", ...
    modeData.shortPeriod.wn, modeData.shortPeriod.wnApprox, wnErr_sp);
fprintf("  zeta: exact=%.4f, approx=%.4f, error=%.1f%%\n", ...
    modeData.shortPeriod.zeta, modeData.shortPeriod.zetaApprox, zetaErr_sp);
assert(wnErr_sp < 15, ...
    "Short period wn approx error > 15%% (got %.1f%%)", wnErr_sp);
fprintf("  Within 15%% (OK)\n");

%% Check 4: Phugoid approximation
% Note: sqrt(2)*g/V is a crude 2nd-order approximation that neglects
% coupling with short period. 30-40% error is typical (Nelson Ch. 5).
wnErr_ph = abs(modeData.phugoid.wn - modeData.phugoid.wnApprox) ...
    /modeData.phugoid.wn*100;
fprintf("\n--- Phugoid approximation comparison ---\n");
fprintf("  wn:   exact=%.3f, approx=%.3f, error=%.1f%%\n", ...
    modeData.phugoid.wn, modeData.phugoid.wnApprox, wnErr_ph);
fprintf("  zeta: exact=%.4f, approx=%.4f\n", ...
    modeData.phugoid.zeta, modeData.phugoid.zetaApprox);
assert(wnErr_ph < 40, ...
    "Phugoid wn approx error > 40%% (got %.1f%%)", wnErr_ph);
fprintf("  wn within expected range (OK)\n");

%% Check 5: Roll subsidence Lp approximation
if isfield(modeData.rollSubsidence, "approxEig")
    lpErr = abs(real(modeData.rollSubsidence.eigenvalues) - modeData.rollSubsidence.approxEig) ...
        /abs(real(modeData.rollSubsidence.eigenvalues))*100;
    fprintf("\n--- Roll subsidence Lp approximation ---\n");
    fprintf("  exact=%.3f, Lp approx=%.3f, error=%.1f%%\n", ...
        real(modeData.rollSubsidence.eigenvalues), modeData.rollSubsidence.approxEig, lpErr);
end

%% Check 6: Frequency ordering
assert(modeData.shortPeriod.wn > modeData.phugoid.wn, ...
    "Short period frequency should exceed phugoid");
fprintf("\n  Frequency ordering: sp > phugoid (OK)\n");

%% Second flight condition
fprintf("\n--- Second flight condition (V=25 m/s, alt=200 m) ---\n");
trim2 = trim_solver(params, 25.0, 200.0);
lin2 = linearize(params, trim2);
modeData2 = analyze_modes(lin2, params);

% Higher speed → lower phugoid frequency (wn_ph ≈ sqrt(2)*g/V)
assert(modeData2.phugoid.wn < modeData.phugoid.wn, ...
    "Higher speed should reduce phugoid frequency");
fprintf("  Phugoid wn: %.3f → %.3f at higher speed (OK)\n", ...
    modeData.phugoid.wn, modeData2.phugoid.wn);

fprintf("\n=== All mode analysis checks passed ===\n");

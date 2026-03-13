%% Hand Calculations: Trim and Stability Validation
% Publishable MATLAB script for generating HTML/PDF derivation document.
% Run: publish("docs/derivations/hand_calcs.m")
%
% Validates:
%   1. Trim conditions at V=18 m/s, alt=100 m (hand calc vs solver)
%   2. Short period frequency approximation
%   3. Phugoid frequency approximation
%
% Reference: Nelson, "Flight Stability and Automatic Control", 2nd Ed

%% Setup
projRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
addpath(fullfile(projRoot, "scripts"));
run(fullfile(projRoot, "scripts", "init_params.m"));

%% 1. Trim Hand Calculation
% Three equilibrium equations for steady, level, unaccelerated flight:
%
% *Lift equation (wind axis):*
%
% $$L + T \sin\alpha = W$$
%
% *Drag equation (wind axis):*
%
% $$T \cos\alpha = D$$
%
% *Pitching moment:*
%
% $$C_{m_0} + C_{m_\alpha} \alpha + C_{m_{\delta_e}} \delta_e = 0$$

V = params.U0;
alt = params.alt0;
[rho, ~, ~, ~] = atmosphere(alt);
qBar = 0.5*rho*V^2;
W = params.m*params.g;
qS = qBar*params.S;

fprintf("Flight condition: V = %.1f m/s, alt = %.0f m\n", V, alt);
fprintf("Dynamic pressure: q = %.2f Pa\n", qBar);
fprintf("Weight: W = %.3f N\n", W);

%% 1a. Solve for alpha iteratively
% From moment equation: delta_e = -(Cm0 + Cma*alpha) / Cmde
% Substitute into lift/drag, iterate on alpha via Newton's method.

a = (W/qS - params.CL0)/params.CLa;  % initial guess (small-angle)
fprintf("\nInitial alpha guess: %.4f deg\n", rad2deg(a));

for iter = 1:20
    de = -(params.Cm0 + params.Cma*a)/params.Cmde;
    CL = params.CL0 + params.CLa*a + params.CLde*de;
    CD = params.CD0 + params.K*CL^2;
    T = qS*CD/cos(a);
    L = qS*CL;
    residual = L + T*sin(a) - W;

    % Numerical Newton step
    da = 1e-8;
    de_p = -(params.Cm0 + params.Cma*(a + da))/params.Cmde;
    CL_p = params.CL0 + params.CLa*(a + da) + params.CLde*de_p;
    CD_p = params.CD0 + params.K*CL_p^2;
    T_p = qS*CD_p/cos(a + da);
    L_p = qS*CL_p;
    res_p = L_p + T_p*sin(a + da) - W;

    a = a - residual/((res_p - residual)/da);
    if abs(residual) < 1e-12
        break
    end
end

deHand = -(params.Cm0 + params.Cma*a)/params.Cmde;
CL_hand = params.CL0 + params.CLa*a + params.CLde*deHand;
CD_hand = params.CD0 + params.K*CL_hand^2;
T_hand = qS*CD_hand/cos(a);

fprintf("\n--- Hand Calculation Results ---\n");
fprintf("  alpha   = %.4f deg\n", rad2deg(a));
fprintf("  delta_e = %.4f deg\n", rad2deg(deHand));
fprintf("  thrust  = %.4f N\n", T_hand);
fprintf("  CL      = %.4f\n", CL_hand);
fprintf("  CD      = %.5f\n", CD_hand);

%% 1b. Compare to trim solver
trim = trim_solver(params, V, alt);

errAlpha = 100*abs(trim.alpha - a)/abs(a);
errDe = 100*abs(trim.de - deHand)/abs(deHand);
errT = 100*abs(trim.thrust - T_hand)/abs(T_hand);

fprintf("\n--- Comparison: Hand Calc vs Solver ---\n");
fprintf("  %-12s  %12s  %12s  %10s\n", "Quantity", "Hand", "Solver", "Error");
fprintf("  %-12s  %12.4f  %12.4f  %10.4f%%\n", "alpha [deg]", ...
    rad2deg(a), rad2deg(trim.alpha), errAlpha);
fprintf("  %-12s  %12.4f  %12.4f  %10.4f%%\n", "de [deg]", ...
    rad2deg(deHand), rad2deg(trim.de), errDe);
fprintf("  %-12s  %12.4f  %12.4f  %10.4f%%\n", "thrust [N]", ...
    T_hand, trim.thrust, errT);

%% 1c. Verify force balance
L_check = trim.qBar*params.S*trim.CL;
D_check = trim.qBar*params.S*trim.CD;
liftResidual = L_check + trim.thrust*sin(trim.alpha) - W;
dragResidual = trim.thrust*cos(trim.alpha) - D_check;

fprintf("\n--- Force Balance Residuals ---\n");
fprintf("  Lift:  L + T*sin(a) - W = %.2e N\n", liftResidual);
fprintf("  Drag:  T*cos(a) - D     = %.2e N\n", dragResidual);

%% 2. Short Period Frequency Approximation
% Nelson Ch. 5: The short period mode is approximated by the [w, q]
% subblock of the longitudinal A matrix (rows/cols 2,3 of A_lon).
%
% $$A_{sp} = \begin{bmatrix} Z_w & U_0 \\ M_w & M_q \end{bmatrix}$$
%
% The eigenvalues of this 2x2 give the short period approximation directly.

linModel = linearize(params, trim);
modeData = analyze_modes(linModel, params);

% Extract [w, q] subblock from Alon = [u, w, q, theta]
Asp = linModel.Alon([2 3], [2 3]);
eigSp = eig(Asp);
wnSpApprox = abs(eigSp(1));  % natural frequency from eigenvalue magnitude
zetaSpApprox = -real(eigSp(1))/wnSpApprox;

wnSpExact = modeData.shortPeriod.wn;
spErr = abs(wnSpExact - wnSpApprox)/wnSpExact*100;

fprintf("\n--- Short Period Approximation ([w,q] subblock) ---\n");
fprintf("  A_sp = [%.4f  %.4f; %.4f  %.4f]\n", Asp(1,1), Asp(1,2), Asp(2,1), Asp(2,2));
fprintf("  wn:   approx=%.3f, exact=%.3f, error=%.1f%%\n", wnSpApprox, wnSpExact, spErr);
fprintf("  zeta: approx=%.4f, exact=%.4f\n", zetaSpApprox, modeData.shortPeriod.zeta);

%% 3. Phugoid Frequency Approximation
% Nelson Eq. 5.54:
%
% $$\omega_{ph} \approx \frac{\sqrt{2} \, g}{U_0}$$
%
% This is a crude 2nd-order approximation that neglects coupling with the
% short period mode. 30-40% error is typical and well-documented.

wnPhApprox = sqrt(2)*params.g/V;
wnPhExact = modeData.phugoid.wn;
phErr = abs(wnPhExact - wnPhApprox)/wnPhExact*100;

fprintf("\n--- Phugoid Approximation ---\n");
fprintf("  wn_ph (approx) = %.3f rad/s\n", wnPhApprox);
fprintf("  wn_ph (exact)  = %.3f rad/s\n", wnPhExact);
fprintf("  Error: %.1f%% (expected 30-40%%)\n", phErr);

%% Summary Table
fprintf("\n===== VALIDATION SUMMARY =====\n");
fprintf("  %-30s  %10s  %10s\n", "Check", "Result", "Status");
fprintf("  %-30s  %10.4f%%  %10s\n", "Trim alpha error", errAlpha, passOrFail(errAlpha < 1));
fprintf("  %-30s  %10.4f%%  %10s\n", "Trim de error", errDe, passOrFail(errDe < 1));
fprintf("  %-30s  %10.4f%%  %10s\n", "Trim thrust error", errT, passOrFail(errT < 1));
fprintf("  %-30s  %10.2e  %10s\n", "Lift balance [N]", abs(liftResidual), passOrFail(abs(liftResidual) < 1e-6));
fprintf("  %-30s  %10.2e  %10s\n", "Drag balance [N]", abs(dragResidual), passOrFail(abs(dragResidual) < 1e-6));
fprintf("  %-30s  %10.1f%%  %10s\n", "SP wn error", spErr, passOrFail(spErr < 15));
fprintf("  %-30s  %10.1f%%  %10s\n", "Phugoid wn error", phErr, passOrFail(phErr < 40));
fprintf("==============================\n");

function s = passOrFail(condition)
% passOrFail  Return PASS or FAIL string based on logical condition.
    if condition
        s = "PASS";
    else
        s = "FAIL";
    end
end

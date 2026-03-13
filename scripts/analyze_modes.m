function modes = analyze_modes(linModel, params)
% analyze_modes  Identify and characterize aircraft dynamic modes.
%   modes = analyze_modes(linModel, params)
%
%   Computes eigenvalues of longitudinal and lateral A matrices, identifies
%   the 5 classic modes, and computes natural frequencies, damping ratios,
%   and textbook approximation comparisons.
%
%   Modes identified:
%     Longitudinal: short period, phugoid
%     Lateral: dutch roll, roll subsidence, spiral
%
%   Inputs:
%       linModel - Linearized model struct from linearize()
%       params   - Aircraft parameters struct
%
%   Outputs:
%       modes - Struct with fields for each mode:
%           shortPeriod, phugoid, dutchRoll, rollSubsidence, spiral
%           Each has: eigenvalues, wn, zeta, period, tHalf (or tDouble)
%           Also: textbook approximation values where applicable

    arguments
        linModel (1,1) struct
        params   (1,1) struct
    end

    trimState = linModel.trimState;
    V = trimState.V;

    %% Longitudinal modes
    eigLon = eig(linModel.Alon);

    % Sort by frequency magnitude (higher freq = short period)
    [~, sortIdx] = sort(abs(imag(eigLon)), "descend");
    eigLon = eigLon(sortIdx);

    % Short period: highest frequency pair
    spEig = eigLon(1:2);
    modes.shortPeriod = characterizeMode(spEig, "Short Period");

    % Phugoid: lower frequency pair
    phEig = eigLon(3:4);
    modes.phugoid = characterizeMode(phEig, "Phugoid");

    %% Lateral-directional modes
    eigLat = eig(linModel.Alat);

    % Separate complex (dutch roll) from real (roll subsidence, spiral)
    complexMask = abs(imag(eigLat)) > 1e-6;
    drEig = eigLat(complexMask);
    realEig = sort(real(eigLat(~complexMask)));  % ascending (most negative first)

    % Dutch roll: complex pair
    modes.dutchRoll = characterizeMode(drEig, "Dutch Roll");

    % Roll subsidence: fastest real mode (most negative)
    modes.rollSubsidence = characterizeMode(realEig(1), "Roll Subsidence");

    % Spiral: slowest real mode (closest to zero)
    modes.spiral = characterizeMode(realEig(end), "Spiral");

    %% Textbook approximations (Nelson Ch. 5)
    [rho, ~, ~, ~] = atmosphere(trimState.altitude);
    qBar = 0.5*rho*V^2;
    qS = qBar*params.S;

    % Dimensional stability derivatives for approximations
    % Zu ≈ -qS*(CLa + CD0)/(m*V)  - but we use the A matrix directly
    Alon = linModel.Alon;  % [u, w, q, theta]

    % Short period approximation (Nelson Eq 5.44):
    %   wn_sp^2 ≈ Zα*Mq/U0 - Mα   (where Zα = U0*Zw, Mα = U0*Mw...)
    %   Actually the 2x2 short-period approx uses [w, q] submatrix
    %   wn_sp^2 = Mq*Zw - Mw  (in dimensional form, dividing out U0)
    % Simpler: just use the [w, q] 2x2 subblock of Alon
    spBlock = Alon([2, 3], [2, 3]);  % [w, q] dynamics
    eigSP_approx = eig(spBlock);
    modes.shortPeriod.wnApprox = abs(eigSP_approx(1));
    modes.shortPeriod.zetaApprox = -real(eigSP_approx(1))/abs(eigSP_approx(1));

    % Phugoid approximation (Nelson Eq 5.52):
    %   wn_ph ≈ sqrt(2)*g/V
    %   zeta_ph ≈ 1/(sqrt(2)) * CD0/CL0_trim
    wnPhApprox = sqrt(2)*params.g/V;
    CL_trim = trimState.CL;
    CD_trim = trimState.CD;
    zetaPhApprox = (1/sqrt(2))*(CD_trim/CL_trim);
    modes.phugoid.wnApprox = wnPhApprox;
    modes.phugoid.zetaApprox = zetaPhApprox;

    % Dutch roll approximation (Nelson Eq 5.77):
    %   wn_dr ≈ sqrt(Nβ*U0)  where Nβ = qS*b*Cnβ/(Izz)
    %   Actually: wn_dr^2 ≈ qS*b*Cnβ/(Izz) * U0... let's use Yv, Nr, Nβ
    %   Simpler: wn_dr ≈ sqrt(qS*Cnβ*b/Izz * V) is not quite right
    %   Use the [v, r] 2x2 subblock of Alat for the approximation
    %   Alat indices: [v(1), p(2), r(3), phi(4), psi(5)]
    drBlock = linModel.Alat([1, 3], [1, 3]);  % [v, r] dynamics
    eigDR_approx = eig(drBlock);
    if any(abs(imag(eigDR_approx)) > 1e-6)
        modes.dutchRoll.wnApprox = abs(eigDR_approx(1));
        modes.dutchRoll.zetaApprox = -real(eigDR_approx(1))/abs(eigDR_approx(1));
    else
        modes.dutchRoll.wnApprox = NaN;
        modes.dutchRoll.zetaApprox = NaN;
    end

    % Roll subsidence approximation: lambda ≈ Lp
    %   Lp = qS*b^2*Clp/(2*V*Ixx)
    Lp_approx = qS*params.b^2*params.Clp/(2*V*params.Ixx);
    modes.rollSubsidence.approxEig = Lp_approx;

    % Spiral approximation: lambda ≈ (Lβ*Nr - Lr*Nβ)/Lβ (simplified)
    %   Not as clean  - skip closed-form, just report the eigenvalue

    %% Print summary
    fprintf("\n========== Dynamic Mode Analysis ==========\n");
    fprintf("Flight condition: V=%.1f m/s, alt=%.0f m\n\n", V, trimState.altitude);

    printMode(modes.shortPeriod);
    fprintf("  Approx: wn=%.3f rad/s, zeta=%.4f\n", ...
        modes.shortPeriod.wnApprox, modes.shortPeriod.zetaApprox);

    printMode(modes.phugoid);
    fprintf("  Approx: wn=%.3f rad/s (sqrt(2)*g/V), zeta=%.4f (CD/CL/sqrt(2))\n", ...
        modes.phugoid.wnApprox, modes.phugoid.zetaApprox);

    printMode(modes.dutchRoll);
    if ~isnan(modes.dutchRoll.wnApprox)
        fprintf("  Approx: wn=%.3f rad/s, zeta=%.4f\n", ...
            modes.dutchRoll.wnApprox, modes.dutchRoll.zetaApprox);
    end

    printMode(modes.rollSubsidence);
    fprintf("  Approx Lp: %.3f (1/s)\n", Lp_approx);

    printMode(modes.spiral);

    fprintf("\n============================================\n");

end

function info = characterizeMode(eigvals, name)
% characterizeMode  Extract frequency, damping, time constants from eigenvalues.

    info.name = name;
    info.eigenvalues = eigvals;

    if length(eigvals) == 2 && abs(imag(eigvals(1))) > 1e-6
        % Oscillatory mode (complex conjugate pair)
        info.wn = abs(eigvals(1));
        info.zeta = -real(eigvals(1))/info.wn;
        info.wd = info.wn*sqrt(1 - info.zeta^2);
        info.period = 2*pi/info.wd;
        sigma = real(eigvals(1));
        if sigma < 0
            info.tHalf = log(2)/abs(sigma);
        else
            info.tDouble = log(2)/abs(sigma);
        end
    elseif length(eigvals) == 1 && abs(imag(eigvals)) < 1e-6
        % Real mode (aperiodic)
        info.wn = abs(real(eigvals));
        info.zeta = 1.0;  % critically/overdamped
        info.timeConstant = 1/abs(real(eigvals));
        sigma = real(eigvals);
        if sigma < 0
            info.tHalf = log(2)/abs(sigma);
        else
            info.tDouble = log(2)/abs(sigma);
        end
    else
        info.wn = NaN;
        info.zeta = NaN;
    end

end

function printMode(info)
% printMode  Print mode characteristics.

    fprintf("%-18s", info.name);
    if length(info.eigenvalues) == 1
        fprintf(" lambda = %.4f", real(info.eigenvalues));
    else
        fprintf(" lambda = %.4f +/- %.4fi", real(info.eigenvalues(1)), ...
            abs(imag(info.eigenvalues(1))));
    end
    fprintf("\n");
    fprintf("  wn=%.3f rad/s, zeta=%.4f", info.wn, info.zeta);
    if isfield(info, "period")
        fprintf(", T=%.2f s", info.period);
    end
    if isfield(info, "timeConstant")
        fprintf(", tau=%.3f s", info.timeConstant);
    end
    if isfield(info, "tHalf")
        fprintf(", t_half=%.2f s", info.tHalf);
    elseif isfield(info, "tDouble")
        fprintf(", t_double=%.2f s", info.tDouble);
    end
    fprintf("\n");

end

%% debug_trim.m - Headless debug script for trim_solver
% Validates trim solution against full wind-axis hand calculations
% at 2 flight conditions. All must match within 1%.

projRoot = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(projRoot, "scripts"));
run(fullfile(projRoot, "scripts", "init_params.m"));

%% Flight conditions to validate
conditions = [
    params.U0, params.alt0;   % Condition 1: nominal (18 m/s, 100 m)
    25.0,      200.0];        % Condition 2: higher speed/altitude

for ic = 1:size(conditions, 1)
    V = conditions(ic, 1);
    alt = conditions(ic, 2);
    fprintf("\n=== Flight Condition %d: V=%.1f m/s, alt=%.0f m ===\n", ic, V, alt);

    %% Solver solution
    trim = trim_solver(params, V, alt);

    %% Full wind-axis hand calculation (iterative)
    % Same 3-equation system the solver uses:
    %   L + T*sin(a) = W
    %   T*cos(a) = D
    %   Cm0 + Cma*a + Cmde*de = 0
    %
    % Iterative approach: guess alpha, solve de from moment eq,
    % compute CL/CD, solve T from drag eq, check lift eq, repeat.

    [rho, ~, ~, ~] = atmosphere(alt);
    qBar = 0.5*rho*V^2;
    W = params.m*params.g;
    qS = qBar*params.S;

    % Initial guess (small-alpha approximation)
    a = (W/qS - params.CL0)/params.CLa;

    for iter = 1:20
        % Moment equilibrium → elevator
        de = -(params.Cm0 + params.Cma*a)/params.Cmde;

        % Aero coefficients at this alpha, de
        CL = params.CL0 + params.CLa*a + params.CLde*de;
        CD = params.CD0 + params.K*CL^2;

        % Drag eq → thrust
        D = qS*CD;
        T = D/cos(a);

        % Lift eq residual: L + T*sin(a) - W = 0
        L = qS*CL;
        residual = L + T*sin(a) - W;

        % Newton step on alpha (dResidual/dalpha)
        % dL/da = qS*CLa, d(T*sin(a))/da ≈ T*cos(a) + sin(a)*dT/da
        % For simplicity, use numerical derivative
        da = 1e-8;
        de_p = -(params.Cm0 + params.Cma*(a + da))/params.Cmde;
        CL_p = params.CL0 + params.CLa*(a + da) + params.CLde*de_p;
        CD_p = params.CD0 + params.K*CL_p^2;
        T_p = qS*CD_p/cos(a + da);
        L_p = qS*CL_p;
        res_p = L_p + T_p*sin(a + da) - W;
        dres_da = (res_p - residual)/da;

        a = a - residual/dres_da;

        if abs(residual) < 1e-12
            break
        end
    end

    % Final values from converged alpha
    de_hand = -(params.Cm0 + params.Cma*a)/params.Cmde;
    CL_hand = params.CL0 + params.CLa*a + params.CLde*de_hand;
    CD_hand = params.CD0 + params.K*CL_hand^2;
    T_hand = qS*CD_hand/cos(a);
    Cm_hand = params.Cm0 + params.Cma*a + params.Cmde*de_hand;
    alpha_hand = a;

    %% Comparison and assertions
    errAlpha = 100*abs(trim.alpha - alpha_hand)/abs(alpha_hand);
    errDe = 100*abs(trim.de - de_hand)/abs(de_hand);
    errT = 100*abs(trim.thrust - T_hand)/abs(T_hand);

    fprintf("\n--- Hand Calculation Comparison ---\n");
    fprintf("  alpha: hand=%.4f deg, solver=%.4f deg, error=%.4f%%\n", ...
        rad2deg(alpha_hand), rad2deg(trim.alpha), errAlpha);
    fprintf("  de:    hand=%.4f deg, solver=%.4f deg, error=%.4f%%\n", ...
        rad2deg(de_hand), rad2deg(trim.de), errDe);
    fprintf("  thrust: hand=%.4f N, solver=%.4f N, error=%.4f%%\n", ...
        T_hand, trim.thrust, errT);
    fprintf("  Cm:    hand=%.2e, solver=%.2e\n", Cm_hand, trim.Cm);

    % 1% match criterion
    assert(errAlpha < 1, "Alpha must match within 1%% (got %.4f%%)", errAlpha);
    assert(errDe < 1, "Elevator must match within 1%% (got %.4f%%)", errDe);
    assert(errT < 1, "Thrust must match within 1%% (got %.4f%%)", errT);
    assert(abs(trim.Cm) < 1e-6, "Trim Cm should be ~0");
    fprintf("  All within 1%% tolerance (OK)\n");

    %% Verify force balance
    L_check = trim.qBar*params.S*trim.CL;
    D_check = trim.qBar*params.S*trim.CD;
    liftErr = abs(L_check + trim.thrust*sin(trim.alpha) - W);
    dragErr = abs(trim.thrust*cos(trim.alpha) - D_check);
    fprintf("  Lift balance residual: %.2e N\n", liftErr);
    fprintf("  Drag balance residual: %.2e N\n", dragErr);
    assert(liftErr < 1e-6, "Lift balance must hold");
    assert(dragErr < 1e-6, "Drag balance must hold");

    %% Physical sanity checks
    if ic == 1
        trim1 = trim;
    end
    if ic == 2
        assert(trim.alpha < trim1.alpha, ...
            "Higher speed should need less alpha");
        assert(trim.thrust > trim1.thrust, ...
            "Higher speed should need more thrust (more drag)");
        fprintf("  Higher speed: less alpha, more thrust (OK)\n");
    end
end

fprintf("\n=== All trim checks passed for %d flight conditions ===\n", ...
    size(conditions, 1));

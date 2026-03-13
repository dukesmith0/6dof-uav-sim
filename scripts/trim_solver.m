function trimState = trim_solver(params, V_trim, alt_trim)
% trim_solver  Compute trim state for straight and level flight.
%   trimState = trim_solver(params, V_trim, alt_trim)
%
%   Finds alpha, elevator deflection, and thrust for steady-state flight
%   at the given airspeed and altitude. Uses fsolve for the 3-equation system:
%     1. Lift = Weight (z-force equilibrium)
%     2. Thrust = Drag (x-force equilibrium)
%     3. Pitching moment = 0 (moment equilibrium)
%
%   Inputs:
%       params   - Aircraft parameters struct
%       V_trim   - Desired trim airspeed [m/s]
%       alt_trim - Desired trim altitude [m]
%
%   Outputs:
%       trimState - Struct with fields:
%           alpha   - Trim angle of attack [rad]
%           de      - Trim elevator deflection [rad]
%           thrust  - Trim thrust [N]
%           CL, CD, Cm - Trim coefficients
%           V, altitude - Flight condition

    arguments
        params   (1,1) struct
        V_trim   (1,1) double
        alt_trim (1,1) double
    end

    % Atmosphere at trim altitude
    [rho, ~, ~, ~] = atmosphere(alt_trim);
    qBar = 0.5*rho*V_trim^2;
    W = params.m*params.g;

    % Initial guess: [alpha, de, thrust]
    alpha0 = (W/(qBar*params.S) - params.CL0)/params.CLa;
    de0 = -(params.Cm0 + params.Cma*alpha0)/params.Cmde;
    CL0_guess = params.CL0 + params.CLa*alpha0 + params.CLde*de0;
    CD0_guess = params.CD0 + params.K*CL0_guess^2;
    T0 = qBar*params.S*CD0_guess;
    x0 = [alpha0; de0; T0];

    % Solve using fsolve (Optimization Toolbox)
    options = optimoptions("fsolve", ...
        Display="off", ...
        FunctionTolerance=1e-12, ...
        StepTolerance=1e-12, ...
        OptimalityTolerance=1e-12);
    [xSol, ~, exitFlag] = fsolve(@trimResidual, x0, options);

    if exitFlag <= 0
        warning("trim_solver:noConvergence", ...
            "Trim solver did not converge (exitFlag=%d).", exitFlag);
    end

    % Pack output
    alpha = xSol(1);
    de = xSol(2);
    thrust = xSol(3);

    CL = params.CL0 + params.CLa*alpha + params.CLde*de;
    CD = params.CD0 + params.K*CL^2;
    Cm = params.Cm0 + params.Cma*alpha + params.Cmde*de;

    trimState.alpha = alpha;
    trimState.de = de;
    trimState.thrust = thrust;
    trimState.CL = CL;
    trimState.CD = CD;
    trimState.Cm = Cm;
    trimState.V = V_trim;
    trimState.altitude = alt_trim;
    trimState.qBar = qBar;

    fprintf("Trim solution (V=%.1f m/s, alt=%.0f m):\n", V_trim, alt_trim);
    fprintf("  alpha = %.3f deg, de = %.3f deg, thrust = %.3f N\n", ...
        rad2deg(alpha), rad2deg(de), thrust);
    fprintf("  CL = %.4f, CD = %.5f, Cm = %.2e\n", CL, CD, Cm);

    function F = trimResidual(x)
    % trimResidual  Residual for trim equations.
    %   x = [alpha; de; thrust]
    %   F = [z-force; x-force; pitching moment] residuals

        a = x(1);    % alpha
        d = x(2);    % elevator
        T = x(3);    % thrust

        CLtrim = params.CL0 + params.CLa*a + params.CLde*d;
        CDtrim = params.CD0 + params.K*CLtrim^2;
        Cmtrim = params.Cm0 + params.Cma*a + params.Cmde*d;

        % Wind-axis force equilibrium for level flight (gamma = 0)
        % L + T*sin(alpha) = W  (lift + thrust vertical component = weight)
        % T*cos(alpha) = D      (thrust horizontal component = drag)
        L = qBar*params.S*CLtrim;
        D = qBar*params.S*CDtrim;
        F = [L + T*sin(a) - W;                      % vertical equilibrium
             T*cos(a) - D;                           % horizontal equilibrium
             qBar*params.S*params.c_bar*Cmtrim];     % pitch moment = 0

    end

end

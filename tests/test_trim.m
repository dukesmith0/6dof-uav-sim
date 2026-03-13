classdef test_trim < matlab.unittest.TestCase
% test_trim  Validate trim solver against wind-axis hand calculations.
%   Runs at 2 flight conditions. All must match within 1%.

    properties (TestParameter)
        FlightCondition = struct( ...
            "Nominal", struct("V", 18.0, "alt", 100.0), ...
            "HighSpeed", struct("V", 25.0, "alt", 200.0))
    end

    properties
        Params
    end

    methods (TestClassSetup)
        function loadParams(testCase)
            projRoot = fileparts(fileparts(mfilename('fullpath')));
            addpath(fullfile(projRoot, "scripts"));
            evalc("run(fullfile(projRoot, 'scripts', 'init_params.m'))");
            testCase.Params = params;
        end
    end

    methods (Test)
        function trimMatchesHandCalc(testCase, FlightCondition)
            % Validate trim solver output vs iterative hand calculation
            V = FlightCondition.V;
            alt = FlightCondition.alt;
            p = testCase.Params;

            % Solver solution
            trim = trim_solver(p, V, alt);

            % Hand calculation (iterative Newton on wind-axis equations)
            [rho, ~, ~, ~] = atmosphere(alt);
            qBar = 0.5*rho*V^2;
            W = p.m*p.g;
            qS = qBar*p.S;

            a = (W/qS - p.CL0)/p.CLa;
            for iter = 1:20
                de = -(p.Cm0 + p.Cma*a)/p.Cmde;
                CL = p.CL0 + p.CLa*a + p.CLde*de;
                CD = p.CD0 + p.K*CL^2;
                D = qS*CD;
                T = D/cos(a);
                L = qS*CL;
                residual = L + T*sin(a) - W;

                da = 1e-8;
                de_p = -(p.Cm0 + p.Cma*(a + da))/p.Cmde;
                CL_p = p.CL0 + p.CLa*(a + da) + p.CLde*de_p;
                CD_p = p.CD0 + p.K*CL_p^2;
                T_p = qS*CD_p/cos(a + da);
                L_p = qS*CL_p;
                res_p = L_p + T_p*sin(a + da) - W;
                dres_da = (res_p - residual)/da;

                a = a - residual/dres_da;
                if abs(residual) < 1e-12
                    break
                end
            end

            alphaHand = a;
            deHand = -(p.Cm0 + p.Cma*a)/p.Cmde;
            CL_h = p.CL0 + p.CLa*a + p.CLde*deHand;
            CD_h = p.CD0 + p.K*CL_h^2;
            thrustHand = qS*CD_h/cos(a);

            % 1% match criterion
            testCase.verifyLessThan( ...
                100*abs(trim.alpha - alphaHand)/abs(alphaHand), 1, ...
                "Alpha must match within 1%");
            testCase.verifyLessThan( ...
                100*abs(trim.de - deHand)/abs(deHand), 1, ...
                "Elevator must match within 1%");
            testCase.verifyLessThan( ...
                100*abs(trim.thrust - thrustHand)/abs(thrustHand), 1, ...
                "Thrust must match within 1%");
        end

        function trimForceBalance(testCase, FlightCondition)
            % Verify L + T*sin(a) = W and T*cos(a) = D at trim
            V = FlightCondition.V;
            alt = FlightCondition.alt;
            p = testCase.Params;

            trim = trim_solver(p, V, alt);
            W = p.m*p.g;
            L = trim.qBar*p.S*trim.CL;
            D = trim.qBar*p.S*trim.CD;

            liftErr = abs(L + trim.thrust*sin(trim.alpha) - W);
            dragErr = abs(trim.thrust*cos(trim.alpha) - D);

            testCase.verifyLessThan(liftErr, 1e-6, "Lift balance must hold");
            testCase.verifyLessThan(dragErr, 1e-6, "Drag balance must hold");
        end

        function trimMomentBalance(testCase, FlightCondition)
            % Verify Cm = 0 at trim
            V = FlightCondition.V;
            alt = FlightCondition.alt;
            p = testCase.Params;

            trim = trim_solver(p, V, alt);
            testCase.verifyLessThan(abs(trim.Cm), 1e-6, "Trim Cm should be ~0");
        end

        function higherSpeedPhysics(testCase)
            % Higher speed should need less alpha and more thrust
            p = testCase.Params;
            trimLow = trim_solver(p, 18.0, 100.0);
            trimHigh = trim_solver(p, 25.0, 200.0);

            testCase.verifyLessThan(trimHigh.alpha, trimLow.alpha, ...
                "Higher speed should need less alpha");
            testCase.verifyGreaterThan(trimHigh.thrust, trimLow.thrust, ...
                "Higher speed should need more thrust");
        end
    end

end

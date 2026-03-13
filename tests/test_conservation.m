classdef test_conservation < matlab.unittest.TestCase
% test_conservation  Energy and momentum conservation checks.
%   Verifies total mechanical energy (KE + PE) is conserved in an
%   unpowered, zero-drag glide. This validates the EOM integration
%   and gravity model are consistent.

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
        function energyConservedZeroDrag(testCase)
            % With zero drag and zero thrust, total mechanical energy
            % (KE + PE) should be conserved within numerical tolerance.
            p = testCase.Params;

            % Zero out all drag
            p.CD0 = 0;
            p.CDa = 0;
            p.K = 0;

            % Short simulation
            p.t_end = 30.0;

            % Run simulation with zero-thrust control
            trimState = trim_solver(testCase.Params, p.U0, p.alt0);
            controlFunc = @(t, state) struct( ...
                "de", trimState.de, ...
                "da", 0, ...
                "dr", 0, ...
                "thrust", 0); %#ok<SETNU>

            % Run in isolated workspace via evalc
            params = p; %#ok<PROPLC>
            evalc("run(fullfile('" + strrep(fileparts(fileparts(mfilename('fullpath'))), '\', '/') + "', 'scripts', 'run_sim.m'))");

            % Compute total mechanical energy at each timestep
            % KE = 0.5*m*V^2, PE = m*g*h (h = altitude = -xD)
            V = results.V;
            h = results.altitude;
            KE = 0.5*p.m*V.^2;
            PE = p.m*p.g*h;
            totalEnergy = KE + PE;

            % Energy should be constant (within 0.1% of initial)
            E0 = totalEnergy(1);
            maxDrift = max(abs(totalEnergy - E0))/E0*100;
            testCase.verifyLessThan(maxDrift, 0.1, ...
                sprintf("Energy drift %.4f%% exceeds 0.1%% tolerance", maxDrift));
        end

        function energyDecreasesWithDrag(testCase)
            % With drag but no thrust, total energy should monotonically
            % decrease (drag dissipates energy).
            p = testCase.Params;
            p.t_end = 10.0;

            % Run with normal drag, zero thrust
            trimState = trim_solver(p, p.U0, p.alt0);
            controlFunc = @(t, state) struct( ...
                "de", trimState.de, ...
                "da", 0, ...
                "dr", 0, ...
                "thrust", 0); %#ok<SETNU>

            params = p; %#ok<PROPLC>
            evalc("run(fullfile('" + strrep(fileparts(fileparts(mfilename('fullpath'))), '\', '/') + "', 'scripts', 'run_sim.m'))");

            V = results.V;
            h = results.altitude;
            totalEnergy = 0.5*p.m*V.^2 + p.m*p.g*h;

            % Final energy should be less than initial (drag dissipation)
            testCase.verifyLessThan(totalEnergy(end), totalEnergy(1), ...
                "Total energy should decrease with drag active");

            % Energy should never increase (no energy source)
            dE = diff(totalEnergy);
            % Allow small positive spikes from numerical noise (< 0.01 J)
            maxIncrease = max(dE);
            testCase.verifyLessThan(maxIncrease, 0.01, ...
                "Energy should not increase without a source");
        end

        function momentumConservedFreefall(testCase)
            % In pure free-fall (no aero, no thrust), linear momentum
            % in NED x and y should be conserved. Vertical momentum
            % should increase linearly (gravity).
            p = testCase.Params;

            % Zero out all aero
            p.CL0 = 0; p.CLa = 0; p.CLq = 0; p.CLde = 0; p.CLa_dot = 0;
            p.CD0 = 0; p.CDa = 0; p.K = 0;
            p.Cm0 = 0; p.Cma = 0; p.Cmq = 0; p.Cmde = 0; p.Cma_dot = 0;
            p.CYb = 0; p.CYp = 0; p.CYr = 0; p.CYda = 0; p.CYdr = 0;
            p.Clb = 0; p.Clp = 0; p.Clr = 0; p.Clda = 0; p.Cldr = 0;
            p.Cnb = 0; p.Cnp = 0; p.Cnr = 0; p.Cnda = 0; p.Cndr = 0;
            p.t_end = 5.0;

            trimState = trim_solver(testCase.Params, p.U0, p.alt0);
            controlFunc = @(t, state) struct( ...
                "de", 0, "da", 0, "dr", 0, "thrust", 0); %#ok<SETNU>

            params = p; %#ok<PROPLC>
            evalc("run(fullfile('" + strrep(fileparts(fileparts(mfilename('fullpath'))), '\', '/') + "', 'scripts', 'run_sim.m'))");

            % Airspeed should remain approximately constant in body x
            % (gravity acts in z, initial v is along x in body frame)
            % Check that horizontal speed (u) doesn't change much
            % Actually in free-fall the body rotates, so check NED velocity
            % NED velocity from position differences
            dt = p.dt;
            xN = results.xN;
            xE = results.xE;
            vN = diff(xN)/dt;
            vE = diff(xE)/dt;

            % Horizontal momentum should be ~constant (no horizontal forces)
            vN_drift = abs(vN(end) - vN(1))/abs(vN(1))*100;
            testCase.verifyLessThan(vN_drift, 5, ...
                "North velocity should be approximately constant in free-fall");
        end
    end

end

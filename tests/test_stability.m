classdef test_stability < matlab.unittest.TestCase
% test_stability  Validate eigenvalue analysis against textbook approximations.
%   Checks mode identification, physical ranges, approximation accuracy,
%   and frequency ordering at nominal and high-speed conditions.

    properties
        Params
        ModeData
        LinModel
    end

    methods (TestClassSetup)
        function computeModes(testCase)
            projRoot = fileparts(fileparts(mfilename('fullpath')));
            addpath(fullfile(projRoot, "scripts"));
            evalc("run(fullfile(projRoot, 'scripts', 'init_params.m'))");
            testCase.Params = params;

            trimState = trim_solver(params, params.U0, params.alt0);
            testCase.LinModel = linearize(params, trimState);
            testCase.ModeData = analyze_modes(testCase.LinModel, params);
        end
    end

    methods (Test)
        function allFiveModesIdentified(testCase)
            m = testCase.ModeData;
            testCase.verifyTrue(isfield(m, "shortPeriod"), "Short period not found");
            testCase.verifyTrue(isfield(m, "phugoid"), "Phugoid not found");
            testCase.verifyTrue(isfield(m, "dutchRoll"), "Dutch roll not found");
            testCase.verifyTrue(isfield(m, "rollSubsidence"), "Roll subsidence not found");
            testCase.verifyTrue(isfield(m, "spiral"), "Spiral not found");
        end

        function shortPeriodPhysicalRange(testCase)
            sp = testCase.ModeData.shortPeriod;
            testCase.verifyGreaterThan(sp.wn, 1.0, ...
                "Short period wn should be > 1 rad/s");
            testCase.verifyGreaterThan(sp.zeta, 0.1, ...
                "Short period should be well damped (zeta > 0.1)");
        end

        function phugoidPhysicalRange(testCase)
            ph = testCase.ModeData.phugoid;
            testCase.verifyGreaterThan(ph.wn, 0.1, ...
                "Phugoid wn should be > 0.1 rad/s");
            testCase.verifyLessThan(ph.wn, 1.5, ...
                "Phugoid wn should be < 1.5 rad/s");
        end

        function dutchRollStable(testCase)
            dr = testCase.ModeData.dutchRoll;
            testCase.verifyGreaterThan(dr.wn, 0.5, ...
                "Dutch roll wn should be > 0.5 rad/s");
            testCase.verifyGreaterThan(dr.zeta, 0, ...
                "Dutch roll should be stable (zeta > 0)");
        end

        function rollSubsidenceFast(testCase)
            rs = testCase.ModeData.rollSubsidence;
            testCase.verifyGreaterThan(rs.wn, 5.0, ...
                "Roll subsidence should be fast (wn > 5)");
        end

        function spiralSlow(testCase)
            sp = testCase.ModeData.spiral;
            testCase.verifyLessThan(sp.wn, 1.0, ...
                "Spiral should be slow (wn < 1)");
        end

        function shortPeriodApproximationWithin15Pct(testCase)
            sp = testCase.ModeData.shortPeriod;
            wnErr = abs(sp.wn - sp.wnApprox)/sp.wn*100;
            testCase.verifyLessThan(wnErr, 15, ...
                "Short period wn approximation error > 15%");
        end

        function phugoidApproximationWithin40Pct(testCase)
            ph = testCase.ModeData.phugoid;
            wnErr = abs(ph.wn - ph.wnApprox)/ph.wn*100;
            testCase.verifyLessThan(wnErr, 40, ...
                "Phugoid wn approximation error > 40%");
        end

        function frequencyOrderingCorrect(testCase)
            m = testCase.ModeData;
            testCase.verifyGreaterThan(m.shortPeriod.wn, m.phugoid.wn, ...
                "Short period frequency should exceed phugoid");
        end

        function higherSpeedReducesPhugoidFrequency(testCase)
            p = testCase.Params;
            trim2 = trim_solver(p, 25.0, 200.0);
            lin2 = linearize(p, trim2);
            mode2 = analyze_modes(lin2, p);

            testCase.verifyLessThan(mode2.phugoid.wn, ...
                testCase.ModeData.phugoid.wn, ...
                "Higher speed should reduce phugoid frequency");
        end
    end

end

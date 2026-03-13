function mcResults = monte_carlo(params, nRuns, gustIntensities)
% monte_carlo  Run N Monte Carlo simulations with Dryden wind gusts.
%   mcResults = monte_carlo(params, nRuns, gustIntensities)
%
%   Runs autopilot holding altitude and heading under random wind gusts.
%   Collects statistics on altitude error, heading error, and airspeed error.
%
%   Inputs:
%       params          - Aircraft parameters from init_params
%       nRuns           - Number of Monte Carlo runs (default 100)
%       gustIntensities - Vector of gust sigma values [m/s] (default [0.5 1.0 2.0])
%
%   Outputs:
%       mcResults - Struct with fields:
%           intensities  - Gust intensity levels tested
%           altError     - [nIntensities x nRuns] max altitude error [m]
%           hdgError     - [nIntensities x nRuns] max heading error [deg]
%           spdError     - [nIntensities x nRuns] max airspeed error [m/s]
%           altRMS       - [nIntensities x nRuns] RMS altitude error [m]
%           hdgRMS       - [nIntensities x nRuns] RMS heading error [deg]
%           spdRMS       - [nIntensities x nRuns] RMS airspeed error [m/s]

    arguments
        params          (1,1) struct
        nRuns           (1,1) double {mustBePositive, mustBeInteger} = 100
        gustIntensities (1,:) double {mustBePositive} = [0.5, 1.0, 2.0]
    end

    nIntensities = length(gustIntensities);

    % Pre-allocate results
    mcResults.intensities = gustIntensities;
    mcResults.altError = zeros(nIntensities, nRuns);
    mcResults.hdgError = zeros(nIntensities, nRuns);
    mcResults.spdError = zeros(nIntensities, nRuns);
    mcResults.altRMS   = zeros(nIntensities, nRuns);
    mcResults.hdgRMS   = zeros(nIntensities, nRuns);
    mcResults.spdRMS   = zeros(nIntensities, nRuns);

    % Setup simulation parameters
    simParams = params;
    simParams.t_end = 60;  % 60s per run

    % Compute trim once
    trimState = trim_solver(simParams, simParams.U0, simParams.alt0);

    % Autopilot commands: hold trim altitude and heading
    commands.altitudeCmd = simParams.alt0;
    commands.headingCmd  = 0;

    fprintf("Monte Carlo: %d runs x %d intensities = %d total sims\n", ...
        nRuns, nIntensities, nRuns*nIntensities);

    for iGust = 1:nIntensities
        sigma = gustIntensities(iGust);
        fprintf("  Intensity %.1f m/s: ", sigma);

        for iRun = 1:nRuns
            % Create gust with unique seed
            gustParams.intensity = sigma;
            gustParams.scaleLength = 100;
            gustParams.seed = (iGust - 1)*nRuns + iRun;

            % Set workspace variables for run_sim
            gustFunc = wind_gust(simParams, gustParams);
            controlFunc = autopilot(trimState, simParams, commands);

            % Run simulation (run_sim is a script, use evalc to suppress output)
            evalc("run(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'scripts', 'run_sim.m'))");

            % Compute errors (skip first 5s for transient settling)
            steadyIdx = results.t >= 5;
            altDeviation = results.altitude(steadyIdx) - simParams.alt0;
            hdgDeviation = rad2deg(results.psi(steadyIdx));
            spdDeviation = results.V(steadyIdx) - simParams.U0;

            mcResults.altError(iGust, iRun) = max(abs(altDeviation));
            mcResults.hdgError(iGust, iRun) = max(abs(hdgDeviation));
            mcResults.spdError(iGust, iRun) = max(abs(spdDeviation));
            mcResults.altRMS(iGust, iRun)   = rms(altDeviation);
            mcResults.hdgRMS(iGust, iRun)   = rms(hdgDeviation);
            mcResults.spdRMS(iGust, iRun)   = rms(spdDeviation);
        end

        fprintf("done\n");
    end

    % Save results
    projRoot = fileparts(fileparts(mfilename('fullpath')));
    resultsDir = fullfile(projRoot, "data", "results");
    save(fullfile(resultsDir, "mc_results.mat"), "mcResults");

    % Summary statistics
    fprintf("\n--- Monte Carlo Summary ---\n");
    fprintf("%-12s  %10s  %10s  %10s\n", "Gust [m/s]", "Alt RMS", "Hdg RMS", "Spd RMS");
    for iGust = 1:nIntensities
        fprintf("%-12.1f  %8.2f m  %8.2f °  %8.2f m/s\n", ...
            gustIntensities(iGust), ...
            mean(mcResults.altRMS(iGust, :)), ...
            mean(mcResults.hdgRMS(iGust, :)), ...
            mean(mcResults.spdRMS(iGust, :)));
    end

end

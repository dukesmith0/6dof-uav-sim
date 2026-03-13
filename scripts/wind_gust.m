function gustFunc = wind_gust(params, gustParams)
% wind_gust  Create a discrete Dryden-like wind gust function.
%   gustFunc = wind_gust(params, gustParams)
%
%   Returns a function handle gustFunc(t) that produces body-frame gust
%   velocities [ug; vg; wg] at time t. Uses band-limited filtered noise
%   to approximate Dryden turbulence spectra.
%
%   Inputs:
%       params     - Aircraft parameters (needs dt, U0)
%       gustParams - Struct with fields:
%           intensity  - Turbulence intensity sigma [m/s] (default 1.0)
%           scaleLength - Turbulence scale length [m] (default 100)
%           seed       - RNG seed for reproducibility (default random)
%
%   Outputs:
%       gustFunc - Function handle @(t) returning [ug; vg; wg] in body frame

    arguments
        params     (1,1) struct
        gustParams (1,1) struct
    end

    % Defaults
    if ~isfield(gustParams, "intensity")
        gustParams.intensity = 1.0;
    end
    if ~isfield(gustParams, "scaleLength")
        gustParams.scaleLength = 100;
    end

    sigma = gustParams.intensity;
    L = gustParams.scaleLength;
    V = params.U0;
    dt = params.dt;

    % Dryden filter time constant: tau = L / V
    tau = L / V;

    % Discrete filter coefficient: alpha = exp(-dt/tau)
    alpha = exp(-dt / tau);

    % Pre-generate noise for the full simulation
    % This ensures reproducibility and avoids state management
    if isfield(gustParams, "seed")
        rng(gustParams.seed);
    end
    nSteps = round(params.t_end / dt) + 1;

    % White noise input scaled for Dryden spectrum
    % sigma_input = sigma * sqrt(2*V/L) * sqrt(dt) for continuous→discrete
    noiseScale = sigma*sqrt(1 - alpha^2);

    % Generate filtered noise for 3 axes (independent)
    gustU = zeros(1, nSteps);
    gustV = zeros(1, nSteps);
    gustW = zeros(1, nSteps);

    noiseU = noiseScale*randn(1, nSteps);
    noiseV = noiseScale*randn(1, nSteps);
    noiseW = noiseScale*randn(1, nSteps);

    for k = 2:nSteps
        gustU(k) = alpha*gustU(k-1) + noiseU(k);
        gustV(k) = alpha*gustV(k-1) + noiseV(k);
        gustW(k) = alpha*gustW(k-1) + noiseW(k);
    end

    % Store time vector for lookup
    tVec = (0:nSteps-1)*dt;

    % Return closure that interpolates gust at any time
    gustFunc = @lookupGust;

    function gust = lookupGust(t)
        % Find nearest time index
        idx = round(t / dt) + 1;
        idx = max(1, min(idx, nSteps));
        gust = [gustU(idx); gustV(idx); gustW(idx)];
    end

end

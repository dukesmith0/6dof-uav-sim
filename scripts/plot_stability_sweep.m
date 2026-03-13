function sweepResults = plot_stability_sweep(params, vRange)
% plot_stability_sweep  Eigenvalue locus vs airspeed sweep.
%   sweepResults = plot_stability_sweep(params, vRange)
%
%   Trims, linearizes, and extracts modes at each airspeed in vRange.
%   Produces:
%     Figure 1: Root locus (complex plane) colored by airspeed
%     Figure 2: Natural frequency vs airspeed for all modes
%     Figure 3: Damping ratio vs airspeed for oscillatory modes
%
%   Inputs:
%       params - Aircraft parameters from init_params
%       vRange - Vector of airspeeds [m/s] (default 12:2:28)
%
%   Outputs:
%       sweepResults - Struct array with mode data at each speed

    arguments
        params (1,1) struct
        vRange (1,:) double {mustBePositive} = 12:2:28
    end

    nSpeeds = length(vRange);

    % Pre-allocate arrays for plotting
    spWn   = zeros(1, nSpeeds);
    spZeta = zeros(1, nSpeeds);
    phWn   = zeros(1, nSpeeds);
    phZeta = zeros(1, nSpeeds);
    drWn   = zeros(1, nSpeeds);
    drZeta = zeros(1, nSpeeds);
    rsEig  = zeros(1, nSpeeds);
    spEig  = zeros(1, nSpeeds);

    % Collect all eigenvalues for root locus
    allLonEig = zeros(4, nSpeeds);
    allLatEig = zeros(5, nSpeeds);

    fprintf("Stability sweep: %d airspeeds from %.0f to %.0f m/s\n", ...
        nSpeeds, vRange(1), vRange(end));

    for k = 1:nSpeeds
        V = vRange(k);

        % Trim at this airspeed
        trimState = trim_solver(params, V, params.alt0);

        % Linearize
        linModel = linearize(params, trimState);

        % Analyze modes (suppress printing)
        evalc("modeData = analyze_modes(linModel, params)");

        % Store results
        sweepResults(k).V = V;
        sweepResults(k).modes = modeData;
        sweepResults(k).linModel = linModel;

        spWn(k)   = modeData.shortPeriod.wn;
        spZeta(k) = modeData.shortPeriod.zeta;
        phWn(k)   = modeData.phugoid.wn;
        phZeta(k) = modeData.phugoid.zeta;
        drWn(k)   = modeData.dutchRoll.wn;
        drZeta(k) = modeData.dutchRoll.zeta;
        rsEig(k)  = real(modeData.rollSubsidence.eigenvalues);
        spEig(k)  = real(modeData.spiral.eigenvalues);

        allLonEig(:, k) = eig(linModel.Alon);
        allLatEig(:, k) = eig(linModel.Alat);

        fprintf("  V=%5.1f m/s: SP wn=%.2f zeta=%.3f | Ph wn=%.3f zeta=%.4f\n", ...
            V, spWn(k), spZeta(k), phWn(k), phZeta(k));
    end

    %% Figure 1: Root locus (complex plane)
    fig1 = figure("Name", "Root Locus vs Airspeed", "Position", [100 100 900 600]);

    % Colormap by airspeed
    cmap = turbo(nSpeeds);

    subplot(1, 2, 1);
    hold on; grid on;
    for k = 1:nSpeeds
        eigVals = allLonEig(:, k);
        plot(real(eigVals), imag(eigVals), "o", ...
            "Color", cmap(k,:), "MarkerSize", 8, "LineWidth", 1.5);
    end
    xline(0, "k--", "LineWidth", 0.5);
    xlabel("Real (1/s)"); ylabel("Imag (rad/s)");
    title("Longitudinal Eigenvalues");
    cb = colorbar; cb.Label.String = "Airspeed (m/s)";
    clim([vRange(1), vRange(end)]);
    colormap(gca, turbo);

    subplot(1, 2, 2);
    hold on; grid on;
    for k = 1:nSpeeds
        eigVals = allLatEig(:, k);
        plot(real(eigVals), imag(eigVals), "o", ...
            "Color", cmap(k,:), "MarkerSize", 8, "LineWidth", 1.5);
    end
    xline(0, "k--", "LineWidth", 0.5);
    xlabel("Real (1/s)"); ylabel("Imag (rad/s)");
    title("Lateral-Directional Eigenvalues");
    cb = colorbar; cb.Label.String = "Airspeed (m/s)";
    clim([vRange(1), vRange(end)]);
    colormap(gca, turbo);

    sgtitle("Root Locus vs Airspeed", "FontSize", 14, "FontWeight", "bold");

    %% Figure 2: Natural frequency vs airspeed
    fig2 = figure("Name", "Natural Frequency vs Airspeed", "Position", [150 150 800 500]);
    hold on; grid on;
    plot(vRange, spWn, "b-o", "LineWidth", 2, "DisplayName", "Short Period");
    plot(vRange, phWn, "r-s", "LineWidth", 2, "DisplayName", "Phugoid");
    plot(vRange, drWn, "g-^", "LineWidth", 2, "DisplayName", "Dutch Roll");
    plot(vRange, abs(rsEig), "m-d", "LineWidth", 2, "DisplayName", "Roll Subsidence |λ|");
    plot(vRange, abs(spEig), "k-v", "LineWidth", 2, "DisplayName", "Spiral |λ|");
    xlabel("Airspeed (m/s)"); ylabel("Natural Frequency (rad/s)");
    title("Mode Frequencies vs Airspeed");
    legend("Location", "northwest");

    %% Figure 3: Damping ratio vs airspeed
    fig3 = figure("Name", "Damping Ratio vs Airspeed", "Position", [200 200 800 500]);
    hold on; grid on;
    plot(vRange, spZeta, "b-o", "LineWidth", 2, "DisplayName", "Short Period");
    plot(vRange, phZeta, "r-s", "LineWidth", 2, "DisplayName", "Phugoid");
    plot(vRange, drZeta, "g-^", "LineWidth", 2, "DisplayName", "Dutch Roll");
    yline(0, "k--", "LineWidth", 0.5);
    xlabel("Airspeed (m/s)"); ylabel("Damping Ratio ζ");
    title("Damping Ratio vs Airspeed");
    legend("Location", "best");

    fprintf("\nStability sweep complete. 3 figures generated.\n");

end

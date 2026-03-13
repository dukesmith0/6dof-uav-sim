function fig = animate_flight(results, options)
% animate_flight  Interactive 3D flight animation with playback controls.
%   fig = animate_flight(results)
%   fig = animate_flight(results, TimeScaling=5, Downsample=5)
%
%   Fixed observer camera showing aircraft flying along the trajectory.
%   Controls: Play/Pause, speed selector, draggable timeline slider,
%   Track toggle (rear chase camera).
%
%   Name-Value Arguments:
%       TimeScaling  - Initial sim seconds per wall second (default 5)
%       Downsample   - Data decimation step (default 5)
%       Waypoints    - Nx3 [N E Alt] matrix (default [])
%       ViewAzEl     - [azimuth elevation] in degrees (default [35 25])

    arguments
        results (1,1) struct
        options.TimeScaling (1,1) double {mustBePositive} = 5
        options.Downsample (1,1) double {mustBePositive, mustBeInteger} = 5
        options.Waypoints (:,3) double = zeros(0,3)
        options.ViewAzEl (1,2) double = [35 25]
    end

    requiredFields = ["t", "xN", "xE", "altitude", "phi", "theta", "psi", "V"];
    for f = requiredFields
        if ~isfield(results, f)
            error("animate_flight:missingField", ...
                "Results struct missing required field: %s", f);
        end
    end

    %% Downsample
    idx = 1:options.Downsample:length(results.t);
    t   = results.t(idx);
    xN  = results.xN(idx);
    xE  = results.xE(idx);
    alt = results.altitude(idx);
    phi = results.phi(idx);
    theta = results.theta(idx);
    psi = results.psi(idx);
    airspeed = results.V(idx);
    hasControls = isfield(results, "controls") && size(results.controls, 2) >= length(results.t);
    hasCommands = isfield(results, "commands") && size(results.commands, 2) >= length(results.t);
    if hasControls
        de = rad2deg(results.controls(1, idx));
        da = rad2deg(results.controls(2, idx));
        dr = rad2deg(results.controls(3, idx));
        thrust = results.controls(4, idx);
    end
    if hasCommands
        de_cmd = rad2deg(results.commands(1, idx));
        da_cmd = rad2deg(results.commands(2, idx));
        dr_cmd = rad2deg(results.commands(3, idx));
    end

    %% Bounding box for axis limits
    rangeMax = max([max(xN)-min(xN), max(xE)-min(xE), max(alt)-min(alt), 50]);

    %% Aircraft shape (simple delta-wing, plot frame: x=fwd, y=right, z=up)
    unitVerts = [
         1.0   0.0   0.0
        -0.3   0.8   0.0
        -0.1   0.0   0.0
        -0.3  -0.8   0.0
        -0.8   0.0   0.0
        -0.8   0.0   0.3
    ];
    realScale = 2.9 / 1.6;  % 1x = real 2.9m wingspan
    modelScale = realScale;
    bodyVerts = modelScale * unitVerts;
    bodyFaces = [1 2 3; 1 3 4; 3 2 5; 3 4 5; 5 3 6];

    %% Create figure with control panel at bottom
    fig = figure("Name", "6-DOF UAV Flight Animation", ...
        "Position", [50 50 1600 850], "Color", [0.15 0.15 0.2]);

    % 3D axes  - left side, leave room at bottom for controls
    ax = axes(fig, "Position", [0.03 0.18 0.52 0.77]);
    hold(ax, "on"); grid(ax, "on");
    xlabel(ax, "North (m)"); ylabel(ax, "East (m)"); zlabel(ax, "Altitude (m)");
    title(ax, "6-DOF UAV Flight Animation");

    pad = rangeMax * 0.15;
    xlim(ax, [min(xN)-pad, max(xN)+pad]);
    ylim(ax, [min(xE)-pad, max(xE)+pad]);
    zlim(ax, [min([0; alt(:)])-pad, max(alt)+pad]);
    view(ax, options.ViewAzEl(1), options.ViewAzEl(2));

    %% Draw static overlays
    nBounds = [min(xN)-50, max(xN)+50];
    eBounds = [min(xE)-50, max(xE)+50];
    [Ng, Eg] = meshgrid(linspace(nBounds(1), nBounds(2), 2), ...
                         linspace(eBounds(1), eBounds(2), 2));
    surf(ax, Ng, Eg, zeros(size(Ng)), ...
        "FaceColor", [0.4 0.7 0.3], "FaceAlpha", 0.25, "EdgeColor", "none");
    plot3(ax, xN, xE, alt, "c--", "LineWidth", 1);
    plot3(ax, xN, xE, zeros(size(xN)), "-", "Color", [0.5 0.5 0.5 0.3]);
    plot3(ax, xN(1), xE(1), alt(1), "go", "MarkerSize", 10, "LineWidth", 2);
    plot3(ax, xN(end), xE(end), alt(end), "rs", "MarkerSize", 10, "LineWidth", 2);

    if ~isempty(options.Waypoints)
        wp = options.Waypoints;
        plot3(ax, wp(:,1), wp(:,2), wp(:,3), ...
            "r^", "MarkerSize", 12, "LineWidth", 2, "MarkerFaceColor", "r");
        for i = 1:size(wp,1)
            plot3(ax, [wp(i,1) wp(i,1)], [wp(i,2) wp(i,2)], ...
                [0 wp(i,3)], "r:", "LineWidth", 1);
        end
    end

    %% Aircraft patch + trail
    hg = hgtransform("Parent", ax);
    faceColors = [
        0.1 0.3 0.9   % top-right wing
        0.1 0.3 0.9   % top-left wing
        0.08 0.2 0.7  % bottom-right
        0.08 0.2 0.7  % bottom-left
        0.9 0.2 0.1   % tail fin
    ];
    hPatch = patch("Parent", hg, "Vertices", bodyVerts, "Faces", bodyFaces, ...
        "FaceVertexCData", faceColors, "FaceColor", "flat", ...
        "EdgeColor", "k", "LineWidth", 1.5);
    trailLine = plot3(ax, xN(1), xE(1), alt(1), "-", ...
        "Color", [1 0.5 0], "LineWidth", 2);

    %% Metric subplots (right side)
    metricLeft = 0.62; metricW = 0.36;
    metricH = 0.17; metricGap = 0.02;
    metricBot = 0.18;
    metricColor = [0.2 0.2 0.25];

    % Subplot 1: Altitude
    ax1 = axes(fig, "Position", [metricLeft metricBot+3*(metricH+metricGap) metricW metricH], ...
        "Color", metricColor, "XColor", "w", "YColor", "w", "FontSize", 8);
    hold(ax1, "on"); grid(ax1, "on");
    plot(ax1, t, alt, "c", "LineWidth", 1);
    ylabel(ax1, "Alt (m)"); xlim(ax1, [t(1) t(end)]);
    ax1.XTickLabel = [];
    cursor1 = xline(ax1, t(1), "r-", "LineWidth", 1.5);
    valTxt1 = text(ax1, t(end), max(alt), "", "Color", "y", "FontSize", 9, ...
        "FontWeight", "bold", "HorizontalAlignment", "right", "VerticalAlignment", "top");

    % Subplot 2: Airspeed
    ax2 = axes(fig, "Position", [metricLeft metricBot+2*(metricH+metricGap) metricW metricH], ...
        "Color", metricColor, "XColor", "w", "YColor", "w", "FontSize", 8);
    hold(ax2, "on"); grid(ax2, "on");
    plot(ax2, t, airspeed, "g", "LineWidth", 1);
    ylabel(ax2, "V (m/s)"); xlim(ax2, [t(1) t(end)]);
    ax2.XTickLabel = [];
    cursor2 = xline(ax2, t(1), "r-", "LineWidth", 1.5);
    valTxt2 = text(ax2, t(end), max(airspeed), "", "Color", "y", "FontSize", 9, ...
        "FontWeight", "bold", "HorizontalAlignment", "right", "VerticalAlignment", "top");

    % Subplot 3: Euler angles
    ax3 = axes(fig, "Position", [metricLeft metricBot+1*(metricH+metricGap) metricW metricH], ...
        "Color", metricColor, "XColor", "w", "YColor", "w", "FontSize", 8);
    hold(ax3, "on"); grid(ax3, "on");
    plot(ax3, t, rad2deg(phi), "m", "LineWidth", 1);
    plot(ax3, t, rad2deg(theta), "Color", [1 0.5 0], "LineWidth", 1);
    plot(ax3, t, rad2deg(psi), "y", "LineWidth", 1);
    ylabel(ax3, "Angle (°)"); xlim(ax3, [t(1) t(end)]);
    legend(ax3, "\phi", "\theta", "\psi", "TextColor", "w", "FontSize", 7, ...
        "Location", "northeast", "Color", [0.25 0.25 0.3]);
    ax3.XTickLabel = [];
    cursor3 = xline(ax3, t(1), "r-", "LineWidth", 1.5);
    valTxt3 = text(ax3, t(end), 0, "", "Color", "y", "FontSize", 8, ...
        "FontWeight", "bold", "HorizontalAlignment", "right", "VerticalAlignment", "top");

    % Subplot 4: Controls (or position if no controls)
    ax4 = axes(fig, "Position", [metricLeft metricBot metricW metricH], ...
        "Color", metricColor, "XColor", "w", "YColor", "w", "FontSize", 8);
    hold(ax4, "on"); grid(ax4, "on");
    if hasControls
        % Post-actuator (actual surface position) - solid lines
        plot(ax4, t, de, "c", "LineWidth", 1.2);
        plot(ax4, t, da, "m", "LineWidth", 1.2);
        plot(ax4, t, dr, "y", "LineWidth", 1.2);
        % Pre-actuator (PID command signal) - dashed, faded
        if hasCommands
            plot(ax4, t, de_cmd, "c--", "LineWidth", 0.7);
            plot(ax4, t, da_cmd, "m--", "LineWidth", 0.7);
            plot(ax4, t, dr_cmd, "y--", "LineWidth", 0.7);
        end
        ylabel(ax4, "Ctrl (°)");
        legend(ax4, "\delta_e", "\delta_a", "\delta_r", "cmd", ...
            "TextColor", "w", "FontSize", 7, ...
            "Location", "northeast", "Color", [0.25 0.25 0.3]);
    else
        plot(ax4, t, xN, "c", "LineWidth", 1);
        plot(ax4, t, xE, "m", "LineWidth", 1);
        ylabel(ax4, "Pos (m)");
        legend(ax4, "N", "E", "TextColor", "w", "FontSize", 7, ...
            "Location", "northeast", "Color", [0.25 0.25 0.3]);
    end
    xlabel(ax4, "Time (s)"); xlim(ax4, [t(1) t(end)]);
    cursor4 = xline(ax4, t(1), "r-", "LineWidth", 1.5);
    valTxt4 = text(ax4, t(end), 0, "", "Color", "y", "FontSize", 8, ...
        "FontWeight", "bold", "HorizontalAlignment", "right", "VerticalAlignment", "top");

    %% UI Controls
    ctrlY = 0.02; ctrlH = 0.04; btnC = [0.3 0.3 0.35];

    % Play/Pause button
    btnPlay = uicontrol(fig, "Style", "pushbutton", "String", "Pause", ...
        "Units", "normalized", "Position", [0.05 ctrlY 0.06 ctrlH], ...
        "BackgroundColor", btnC, "ForegroundColor", "w", "FontWeight", "bold", ...
        "Callback", @onPlayPause);

    % Speed buttons
    speeds = [1 2 5 10];
    speedBtns = gobjects(1, length(speeds));
    for si = 1:length(speeds)
        xPos = 0.12 + (si-1)*0.05;
        speedBtns(si) = uicontrol(fig, "Style", "pushbutton", ...
            "String", sprintf("%dx", speeds(si)), ...
            "Units", "normalized", "Position", [xPos ctrlY 0.04 ctrlH], ...
            "BackgroundColor", btnC, "ForegroundColor", "w", ...
            "Callback", @(~,~) onSpeedChange(speeds(si)));
    end

    % Track toggle button
    btnTrack = uicontrol(fig, "Style", "togglebutton", "String", "Track", ...
        "Units", "normalized", "Position", [0.33 ctrlY 0.06 ctrlH], ...
        "BackgroundColor", btnC, "ForegroundColor", "w", "FontWeight", "bold", ...
        "Callback", @onTrackToggle);

    % Save original view for restoring
    origXLim = xlim(ax); origYLim = ylim(ax); origZLim = zlim(ax);
    origAzEl = options.ViewAzEl;

    % Timeline slider
    slider = uicontrol(fig, "Style", "slider", ...
        "Units", "normalized", "Position", [0.40 ctrlY 0.40 ctrlH], ...
        "Min", t(1), "Max", t(end), "Value", t(1), ...
        "BackgroundColor", [0.25 0.25 0.3], ...
        "Callback", @onSliderChange);
    addlistener(slider, "Value", "PostSet", @onSliderDrag);

    % Time label
    timeLabel = uicontrol(fig, "Style", "text", ...
        "Units", "normalized", "Position", [0.81 ctrlY 0.14 ctrlH], ...
        "String", sprintf("t = %.1f / %.1f s", t(1), t(end)), ...
        "BackgroundColor", [0.15 0.15 0.2], "ForegroundColor", "w", ...
        "FontSize", 10, "HorizontalAlignment", "left");

    % Model size slider (second row)
    ctrl2Y = 0.07;
    uicontrol(fig, "Style", "text", ...
        "Units", "normalized", "Position", [0.05 ctrl2Y 0.08 ctrlH], ...
        "String", "Size:", "BackgroundColor", [0.15 0.15 0.2], ...
        "ForegroundColor", "w", "FontSize", 10, "HorizontalAlignment", "right");
    sizeSlider = uicontrol(fig, "Style", "slider", ...
        "Units", "normalized", "Position", [0.14 ctrl2Y 0.20 ctrlH], ...
        "Min", 1, "Max", 20, "Value", 1, ...
        "BackgroundColor", [0.25 0.25 0.3], ...
        "Callback", @onSizeChange);
    addlistener(sizeSlider, "Value", "PostSet", @onSizeChange);
    sizeLabel = uicontrol(fig, "Style", "text", ...
        "Units", "normalized", "Position", [0.35 ctrl2Y 0.06 ctrlH], ...
        "String", "1x", "BackgroundColor", [0.15 0.15 0.2], ...
        "ForegroundColor", "w", "FontSize", 10, "HorizontalAlignment", "left");

    %% Animation state
    state.playing = true;
    state.speed = options.TimeScaling;
    state.simTime = t(1);
    state.lastTic = tic;
    state.dragging = false;
    state.tracking = false;

    highlightSpeedBtn(state.speed);
    updateFrame(state.simTime);
    drawnow;

    %% Create timer for animation
    animTimer = timer("ExecutionMode", "fixedRate", "Period", 1/30, ...
        "TimerFcn", @onTimerTick, "Tag", "AnimFlightTimer");
    fig.CloseRequestFcn = @onFigClose;
    start(animTimer);

    %% --- Nested callbacks (share state, hg, trailLine, etc.) ---

    function onTimerTick(~, ~)
        if ~isvalid(fig); return; end
        if ~state.playing; return; end

        elapsed = toc(state.lastTic);
        state.lastTic = tic;
        state.simTime = state.simTime + elapsed * state.speed;

        if state.simTime >= t(end)
            state.simTime = t(end);
            state.playing = false;
            btnPlay.String = "Play";
        end

        slider.Value = state.simTime;
        updateFrame(state.simTime);
    end

    function onPlayPause(~, ~)
        state.playing = ~state.playing;
        if state.playing
            btnPlay.String = "Pause";
            state.lastTic = tic;
            if state.simTime >= t(end)
                state.simTime = t(1);
            end
        else
            btnPlay.String = "Play";
        end
    end

    function onSpeedChange(newSpeed)
        state.speed = newSpeed;
        state.lastTic = tic;
        highlightSpeedBtn(newSpeed);
    end

    function onSliderChange(~, ~)
        state.simTime = slider.Value;
        state.lastTic = tic;
        updateFrame(state.simTime);
    end

    function onSliderDrag(~, ~)
        if ~isvalid(fig); return; end
        state.simTime = slider.Value;
        state.lastTic = tic;
        updateFrame(state.simTime);
    end

    function onTrackToggle(~, ~)
        state.tracking = logical(btnTrack.Value);
        if state.tracking
            btnTrack.BackgroundColor = [0.2 0.5 0.8];
        else
            btnTrack.BackgroundColor = btnC;
            xlim(ax, origXLim); ylim(ax, origYLim); zlim(ax, origZLim);
            view(ax, origAzEl(1), origAzEl(2));
        end
        updateFrame(state.simTime);
    end

    function onSizeChange(~, ~)
        if ~isvalid(fig); return; end
        s = round(sizeSlider.Value);
        sizeLabel.String = sprintf("%dx", s);
        hPatch.Vertices = s * realScale * unitVerts;
    end

    function highlightSpeedBtn(activeSpeed)
        for sj = 1:length(speeds)
            if speeds(sj) == activeSpeed
                speedBtns(sj).BackgroundColor = [0.2 0.5 0.8];
            else
                speedBtns(sj).BackgroundColor = btnC;
            end
        end
    end

    function updateFrame(simT)
        simT = max(t(1), min(t(end), simT));

        cn = interp1(t, xN, simT);
        ce = interp1(t, xE, simT);
        ca = interp1(t, alt, simT);
        cp = interp1(t, phi, simT);
        ct = interp1(t, theta, simT);
        cs = interp1(t, psi, simT);

        hg.Matrix = makehgtform("translate", [cn, ce, ca]) ...
                  * makehgtform("zrotate", cs) ...
                  * makehgtform("yrotate", -ct) ...
                  * makehgtform("xrotate", -cp);

        trailIdx = t <= simT;
        set(trailLine, "XData", xN(trailIdx), "YData", xE(trailIdx), ...
            "ZData", alt(trailIdx));

        timeLabel.String = sprintf("t = %.1f / %.1f s", simT, t(end));

        % Update metric cursors and value annotations
        cursor1.Value = simT; cursor2.Value = simT;
        cursor3.Value = simT; cursor4.Value = simT;

        valTxt1.String = sprintf("%.1f m", ca);
        cV = interp1(t, airspeed, simT);
        valTxt2.String = sprintf("%.1f m/s", cV);
        valTxt3.String = sprintf("\\phi=%.1f  \\theta=%.1f  \\psi=%.1f°", ...
            rad2deg(cp), rad2deg(ct), rad2deg(cs));
        if hasControls
            cde = interp1(t, de, simT);
            cda = interp1(t, da, simT);
            cdr = interp1(t, dr, simT);
            valTxt4.String = sprintf("de=%.1f  da=%.1f  dr=%.1f°", cde, cda, cdr);
        end

        if state.tracking
            % Shift axis limits to center on drone, preserving zoom range
            xl = xlim(ax); halfX = (xl(2) - xl(1)) / 2;
            yl = ylim(ax); halfY = (yl(2) - yl(1)) / 2;
            zl = zlim(ax); halfZ = (zl(2) - zl(1)) / 2;
            xlim(ax, [cn - halfX, cn + halfX]);
            ylim(ax, [ce - halfY, ce + halfY]);
            zlim(ax, [ca - halfZ, ca + halfZ]);
        end

        drawnow limitrate;
    end

    function onFigClose(~, ~)
        if isvalid(animTimer)
            stop(animTimer);
            delete(animTimer);
        end
        delete(fig);
    end
end

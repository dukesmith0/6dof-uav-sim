function commands = waypoint_guidance(waypoints, options)
% waypoint_guidance  Generate autopilot commands to fly a waypoint sequence.
%   commands = waypoint_guidance(waypoints)
%   commands = waypoint_guidance(waypoints, ArrivalRadius=30, LoiterRadius=100)
%
%   Creates heading and altitude command functions that guide the aircraft
%   through a sequence of waypoints. At the final waypoint, the aircraft
%   enters a circular loiter orbit.
%
%   Inputs:
%       waypoints - Nx3 matrix [North East Altitude] in meters, one row per waypoint
%
%   Name-Value Arguments:
%       ArrivalRadius  - Horizontal distance to count as "arrived" [m] (default 30)
%       LoiterRadius   - Orbit radius at final waypoint [m] (default 100)
%       LoiterDir      - Orbit direction: "right" or "left" (default "right")
%
%   Outputs:
%       commands - Struct with fields:
%           altitudeCmd  - @(t, state) returning altitude command [m]
%           headingCmd   - @(t, state) returning heading command [rad]
%           waypointInfo - @() returning struct with current waypoint index and status
%
%   The command functions accept (t, stateVec) where stateVec is the 13-element
%   state vector from run_sim.m. This requires a modified autopilot that passes
%   the state vector to the command functions, OR you can use the wrapper
%   autopilot_waypoint() which handles this automatically.

    arguments
        waypoints (:,3) double
        options.ArrivalRadius (1,1) double {mustBePositive} = 30
        options.LoiterRadius (1,1) double {mustBePositive} = 100
        options.LoiterDir string {mustBeMember(options.LoiterDir, ["right", "left"])} = "right"
    end

    nWaypoints = size(waypoints, 1);
    assert(nWaypoints >= 1, "waypoint_guidance:empty", "At least one waypoint required");

    % State: current waypoint index and loiter status
    wpIdx = 1;
    loitering = false;
    loiterAngle = 0;  % current angle on loiter circle

    % Loiter direction sign (+1 = right/clockwise, -1 = left/CCW)
    loiterSign = 1;
    if options.LoiterDir == "left"
        loiterSign = -1;
    end

    % Build command struct with closure-based functions
    commands.altitudeCmd = @altCmd;
    commands.headingCmd  = @hdgCmd;
    commands.waypointInfo = @getInfo;

    function alt = altCmd(~, stateVec)
        updateWaypoint(stateVec);
        if loitering
            alt = waypoints(nWaypoints, 3);
        else
            alt = waypoints(wpIdx, 3);
        end
    end

    function hdg = hdgCmd(~, stateVec)
        updateWaypoint(stateVec);

        posN = stateVec(11);
        posE = stateVec(12);

        if loitering
            % Circular orbit around final waypoint
            wpN = waypoints(nWaypoints, 1);
            wpE = waypoints(nWaypoints, 2);
            R = options.LoiterRadius;

            % Current angle from waypoint center to aircraft
            dN = posN - wpN;
            dE = posE - wpE;
            currentAngle = atan2(dE, dN);

            % Target point is 45 degrees ahead on the circle
            targetAngle = currentAngle + loiterSign*deg2rad(45);
            targetN = wpN + R*cos(targetAngle);
            targetE = wpE + R*sin(targetAngle);

            hdg = atan2(targetE - posE, targetN - posN);
            loiterAngle = currentAngle;
        else
            % Head toward current waypoint
            wpN = waypoints(wpIdx, 1);
            wpE = waypoints(wpIdx, 2);
            hdg = atan2(wpE - posE, wpN - posN);
        end
    end

    function updateWaypoint(stateVec)
        if loitering
            return;
        end

        posN = stateVec(11);
        posE = stateVec(12);

        % Check arrival at current waypoint
        dN = waypoints(wpIdx, 1) - posN;
        dE = waypoints(wpIdx, 2) - posE;
        dist = sqrt(dN^2 + dE^2);

        if dist < options.ArrivalRadius
            if wpIdx < nWaypoints
                wpIdx = wpIdx + 1;
            else
                loitering = true;
                fprintf("  Waypoint %d reached  - entering loiter orbit (R=%.0fm)\n", ...
                    wpIdx, options.LoiterRadius);
            end
        end
    end

    function info = getInfo()
        info.waypointIndex = wpIdx;
        info.totalWaypoints = nWaypoints;
        info.loitering = loitering;
        info.loiterAngle = loiterAngle;
    end

end

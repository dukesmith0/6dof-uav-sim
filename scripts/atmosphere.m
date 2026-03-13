function [rho, pressure, temperature, speedOfSound] = atmosphere(altitude)
% atmosphere  Compute ISA standard atmosphere properties at a given altitude.
%   [rho, pressure, temperature, speedOfSound] = atmosphere(altitude)
%
%   Implements the International Standard Atmosphere (ISA) model for the
%   troposphere (0-11 km). Uses linear temperature lapse rate.
%
%   Inputs:
%       altitude - Geometric altitude [m] (0 to 11000 m)
%
%   Outputs:
%       rho          - Air density [kg/m^3]
%       pressure     - Static pressure [Pa]
%       temperature  - Temperature [K]
%       speedOfSound - Speed of sound [m/s]
%
%   Reference: U.S. Standard Atmosphere, 1976

    arguments
        altitude (:,:) double
    end

    % ISA sea-level constants
    T0 = 288.15;         % [K] sea-level temperature
    P0 = 101325.0;       % [Pa] sea-level pressure
    rho0 = 1.225;        % [kg/m^3] sea-level density
    lapseRate = -0.0065;  % [K/m] temperature lapse rate (troposphere)
    g = 9.80665;          % [m/s^2] gravitational acceleration
    R = 287.0531;         % [J/(kg*K)] specific gas constant for air
    gamma = 1.4;          % ratio of specific heats

    % Clamp altitude to troposphere
    alt = max(0, min(altitude, 11000));

    % Temperature (linear lapse)
    temperature = T0 + lapseRate*alt;

    % Pressure (barometric formula)
    pressure = P0*(temperature/T0).^(-g/(lapseRate*R));

    % Density (ideal gas law)
    rho = pressure./(R*temperature);

    % Speed of sound
    speedOfSound = sqrt(gamma*R*temperature);

end

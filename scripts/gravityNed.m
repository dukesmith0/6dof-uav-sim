function gravForceBody = gravityNed(mass, quat, g)
% gravityNed  Compute gravity force in body frame from NED gravity vector.
%   gravForceBody = gravityNed(mass, quat, g)
%
%   Flat-earth model: gravity acts in NED +z direction (down).
%   Rotates into body frame using the attitude quaternion.
%
%   Inputs:
%       mass - Aircraft mass [kg]
%       quat - Attitude quaternion [w x y z] (4x1)
%       g    - Gravitational acceleration [m/s^2]
%
%   Outputs:
%       gravForceBody - Gravity force in body frame [Fx; Fy; Fz] (3x1) [N]

    arguments
        mass (1,1) double
        quat (4,1) double
        g    (1,1) double
    end

    % NED gravity vector: [0; 0; m*g] (positive down)
    gravNed = [0; 0; mass*g];

    % Rotation matrix from NED to body (using quaternion)
    % quat = [w x y z]
    w = quat(1); x = quat(2); y = quat(3); z = quat(4);

    R_ned2body = [1 - 2*(y^2 + z^2),     2*(x*y + w*z),       2*(x*z - w*y);
                  2*(x*y - w*z),           1 - 2*(x^2 + z^2),  2*(y*z + w*x);
                  2*(x*z + w*y),           2*(y*z - w*x),       1 - 2*(x^2 + y^2)];

    gravForceBody = R_ned2body * gravNed;

end

function stateDerivative = eom6dof(state, forces, moments, params)
% eom6dof  Quaternion-based 6-DOF rigid body equations of motion.
%   stateDerivative = eom6dof(state, forces, moments, params)
%
%   Flat-earth, rigid body EOM with quaternion attitude representation.
%   State vector: [u v w p q r q0 q1 q2 q3 xN xE xD]
%     u,v,w     - body velocity components [m/s]
%     p,q,r     - body angular rates [rad/s]
%     q0..q3    - attitude quaternion [w x y z]
%     xN,xE,xD  - NED position [m]
%
%   Inputs:
%       state   - 13x1 state vector
%       forces  - Total forces in body frame [Fx; Fy; Fz] [N]
%       moments - Total moments in body frame [L; M; N] [N*m]
%       params  - Aircraft parameters struct
%
%   Outputs:
%       stateDerivative - 13x1 derivative of state vector
%
%   Reference: Stevens & Lewis Ch. 1, Nelson Ch. 4

    arguments
        state   (13,1) double
        forces  (3,1)  double
        moments (3,1)  double
        params  (1,1)  struct
    end

    % Unpack state
    u = state(1);  v = state(2);  w = state(3);
    p = state(4);  q = state(5);  r = state(6);
    q0 = state(7); q1 = state(8); q2 = state(9); q3 = state(10);

    % Mass and inertia
    m = params.m;
    I = params.I;
    Iinv = inv(I);

    % Unpack forces and moments
    Fx = forces(1); Fy = forces(2); Fz = forces(3);
    L = moments(1); M = moments(2); N = moments(3);

    %% Translational EOM (body frame)
    % F = m*a + omega x (m*V)
    du = Fx/m + r*v - q*w;
    dv = Fy/m - r*u + p*w;
    dw = Fz/m + q*u - p*v;

    %% Rotational EOM (body frame)
    % I*omega_dot = M - omega x (I*omega)
    omega = [p; q; r];
    omegaDot = Iinv*(moments - cross(omega, I*omega));
    dp = omegaDot(1);
    dq = omegaDot(2);
    dr = omegaDot(3);

    %% Quaternion kinematics
    % q_dot = 0.5 * Omega * q
    dq0 = 0.5*(-q1*p - q2*q - q3*r);
    dq1 = 0.5*( q0*p + q2*r - q3*q);
    dq2 = 0.5*( q0*q - q1*r + q3*p);
    dq3 = 0.5*( q0*r + q1*q - q2*p);

    %% NED position kinematics
    % R_body2ned * [u; v; w]
    R = quat2Dcm(q0, q1, q2, q3);
    velNed = R * [u; v; w];
    dxN = velNed(1);
    dxE = velNed(2);
    dxD = velNed(3);

    %% Assemble state derivative
    stateDerivative = [du; dv; dw; dp; dq; dr; dq0; dq1; dq2; dq3; dxN; dxE; dxD];

end

function R = quat2Dcm(q0, q1, q2, q3)
% quat2Dcm  Convert quaternion to body-to-NED rotation matrix.
%   R = quat2Dcm(q0, q1, q2, q3)
%   q0=w, q1=x, q2=y, q3=z

    R = [1 - 2*(q2^2 + q3^2),   2*(q1*q2 - q0*q3),   2*(q1*q3 + q0*q2);
         2*(q1*q2 + q0*q3),     1 - 2*(q1^2 + q3^2),  2*(q2*q3 - q0*q1);
         2*(q1*q3 - q0*q2),     2*(q2*q3 + q0*q1),    1 - 2*(q1^2 + q2^2)];

end

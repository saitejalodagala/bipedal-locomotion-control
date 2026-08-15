function [u, y, ydot, A_matrix] = FeedbackLinearization(q, qdot, h0, hd, dhd_dth, d2hd_dth2, c_theta, params, Kp, Kd, epsilon)
% FEEDBACKLINEARIZATION Hybrid Zero Dynamics (HZD) input-output feedback
% linearization controller driving virtual constraints y = h0(q) - hd(theta) -> 0.
%
% Output Definition:
%   y = H0*q - hd(theta(q))
%   where theta(q) = c_theta * q is the continuous gait phasing variable.
%
% Decoupling Matrix:
%   A(q) = (dh/dq) * inv(M(q)) * B
%   Lf2h = (dh/dq) * inv(M(q)) * (-C(q,qdot)*qdot - G(q)) + d/dt(dh/dq)*qdot
%
% Control Law:
%   u = inv(A(q)) * [ v - Lf2h ]
%   v = -(1/epsilon^2)*Kp*y - (1/epsilon)*Kd*ydot

    if nargin < 9  || isempty(Kp),      Kp = 250.0 * eye(4); end
    if nargin < 10 || isempty(Kd),      Kd = 30.0 * eye(4);  end
    if nargin < 11 || isempty(epsilon), epsilon = 1.0;        end

    if isscalar(Kp), Kp = Kp * eye(4); end
    if isscalar(Kd), Kd = Kd * eye(4); end

    % 1. Compute Phasing Variable theta and its time derivative
    theta = c_theta * q;
    thetadot = c_theta * qdot;

    % 2. Jacobian of Output: dh/dq = H0 - (dhd/dtheta) * c_theta
    H0 = h0; % 4x5 matrix
    dh_dq = H0 - dhd_dth * c_theta; % 4x5

    % 3. Output tracking errors
    y = H0 * q - hd;
    ydot = dh_dq * qdot;

    % 4. System Dynamics
    [M, C_qdot, G, B] = LagrangeBipedDynamics(q, qdot, params);

    % 5. Decoupling Matrix A(q) (4x4)
    M_inv = inv(M);
    A_matrix = dh_dq * M_inv * B;

    % 6. Second Lie Derivative Lf2h
    % Derivative of dh_dq: d(dh_dq)/dt = - (d2hd_dth2 * thetadot) * c_theta
    ddh_dq_dt = - (d2hd_dth2 * thetadot) * c_theta;
    
    Lf2h = dh_dq * M_inv * (-C_qdot - G) + ddh_dq_dt * qdot;

    % 7. Virtual Constraint Stabilization Input
    v = -(1 / epsilon^2) * Kp * y - (1 / epsilon) * Kd * ydot;

    % 8. Output Torques
    u_raw = A_matrix \ (v - Lf2h);

    % Torque saturation
    tau_max = params.torque_max;
    u = max(min(u_raw, tau_max), -tau_max);
end

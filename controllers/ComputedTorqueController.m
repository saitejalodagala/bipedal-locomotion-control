function [u, tau_raw, e, edot] = ComputedTorqueController(q, qdot, qd, qdot_d, qddot_d, params, Kp, Kd)
% COMPUTEDTORQUECONTROLLER Full non-linear feedback linearization and computed
% torque control for the 5-link planar biped.
%
% Mathematical Formulation:
%   Given: M(q)*q_ddot + C(q,q_dot)*q_dot + G(q) = B*u
%   Desired acceleration with PD error correction:
%     a_cmd = qddot_d + Kp*(qd - q) + Kd*(qdot_d - qdot)
%   Torque control law:
%     u = pinv(B) * [ M(q)*a_cmd + C(q,q_dot)*q_dot + G(q) ]
%
% Inputs:
%   q       - 5x1 Current joint coordinates
%   qdot    - 5x1 Current joint velocities
%   qd      - 5x1 Desired joint coordinates
%   qdot_d  - 5x1 Desired joint velocities
%   qddot_d - 5x1 Desired joint accelerations
%   params  - Robot parameter struct
%   Kp      - Proportional gain (scalar or 5x5 diagonal matrix)
%   Kd      - Derivative gain (scalar or 5x5 diagonal matrix)
%
% Outputs:
%   u       - 4x1 Saturated control torques [u_sk; u_sh; u_wh; u_wk]
%   tau_raw - 4x1 Unsaturated control torques
%   e       - 5x1 Coordinate tracking error (qd - q)
%   edot    - 5x1 Velocity tracking error (qdot_d - qdot)

    if nargin < 6 || isempty(params), params = Biped5LinkParams(); end
    if nargin < 7 || isempty(Kp),     Kp = 400.0 * eye(5); end
    if nargin < 8 || isempty(Kd),     Kd = 40.0 * eye(5);  end

    if isscalar(Kp), Kp = Kp * eye(5); end
    if isscalar(Kd), Kd = Kd * eye(5); end

    % Tracking errors
    e    = qd - q;
    edot = qdot_d - qdot;

    % Evaluate dynamics
    [M, C_qdot, G, B] = LagrangeBipedDynamics(q, qdot, params);

    % Commanded acceleration
    a_cmd = qddot_d + Kp * e + Kd * edot;

    % Required generalized force
    tau_gen = M * a_cmd + C_qdot + G;

    % Project onto actuator space via Moore-Penrose pseudo-inverse
    % Since B is 5x4, pinv(B) maps 5D generalized torque to 4 actuators
    B_pinv = pinv(B);
    tau_raw = B_pinv * tau_gen;

    % Apply actuator torque saturation
    tau_max = params.torque_max;
    u = max(min(tau_raw, tau_max), -tau_max);
end

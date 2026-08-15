function [u, e_rel, edot_rel] = PDGravityCompController(q, qdot, q_rel_d, qdot_rel_d, params, Kp, Kd)
% PDGRAVITYCOMPCONTROLLER Joint-space PD controller with model-based gravity
% compensation for planar biped robots.
%
% Mathematical Formulation:
%   q_rel = [theta2 - theta1; theta3 - theta2; theta4 - theta3; theta5 - theta4]
%   u = pinv(B)*G(q) + Kp*(q_rel_d - q_rel) + Kd*(qdot_rel_d - qdot_rel)
%
% Inputs:
%   q          - 5x1 Generalized coordinates
%   qdot       - 5x1 Generalized velocities
%   q_rel_d    - 4x1 Desired relative joint angles [stance_knee; stance_hip; swing_hip; swing_knee]
%   qdot_rel_d - 4x1 Desired relative joint velocities
%   params     - Robot parameter struct
%   Kp         - 4x4 Proportional gain matrix (or scalar)
%   Kd         - 4x4 Derivative gain matrix (or scalar)
%
% Outputs:
%   u          - 4x1 Actuator torques
%   e_rel      - 4x1 Relative joint tracking errors
%   edot_rel   - 4x1 Relative joint velocity tracking errors

    if nargin < 5 || isempty(params), params = Biped5LinkParams(); end
    if nargin < 6 || isempty(Kp),     Kp = 350.0 * eye(4); end
    if nargin < 7 || isempty(Kd),     Kd = 35.0 * eye(4);  end

    if isscalar(Kp), Kp = Kp * eye(4); end
    if isscalar(Kd), Kd = Kd * eye(4); end

    % Compute current relative joint angles and velocities
    % Mapping: H_rel * q = q_rel
    H_rel = [
        -1,  1,  0,  0,  0;  % stance knee: theta2 - theta1
         0, -1,  1,  0,  0;  % stance hip:  theta3 - theta2
         0,  0, -1,  1,  0;  % swing hip:   theta4 - theta3
         0,  0,  0, -1,  1   % swing knee:  theta5 - theta4
    ];

    q_rel    = H_rel * q;
    qdot_rel = H_rel * qdot;

    % Relative tracking errors
    e_rel    = q_rel_d - q_rel;
    edot_rel = qdot_rel_d - qdot_rel;

    % Gravity generalized forces
    [~, ~, G, B] = LagrangeBipedDynamics(q, qdot, params);

    % Feedforward gravity torque projected into actuator space
    tau_grav = pinv(B) * G;

    % Total control torque
    u_raw = tau_grav + Kp * e_rel + Kd * edot_rel;

    % Saturation
    tau_max = params.torque_max;
    u = max(min(u_raw, tau_max), -tau_max);
end

function [M, C_qdot, G, B, kin] = LagrangeBipedDynamics(q, qdot, params)
% LAGRANGEBIPEDDYNAMICS Computes the dynamic and kinematic equations of motion 
% for a 5-link planar biped during the single support phase.
%
% Mathematical Model:
%   M(q)*q_ddot + C(q, q_dot)*q_dot + G(q) = B*u + J_ext'*F_ext
%
% Inputs:
%   q     - 5x1 Generalized coordinates [theta1; theta2; theta3; theta4; theta5]
%           (absolute angles with respect to vertical)
%   qdot  - 5x1 Generalized velocities [theta1_dot; ...; theta5_dot]
%   params- Struct from Biped5LinkParams()
%
% Outputs:
%   M      - 5x5 Symmetric positive-definite Inertia matrix
%   C_qdot - 5x1 Coriolis and centrifugal generalized forces vector
%   G      - 5x1 Gravitational generalized forces vector
%   B      - 5x4 Actuation matrix
%   kin    - Struct of joint/link positions, CoMs, and Jacobians
%
% Reference: Westervelt et al., "Feedback Control of Dynamic Bipedal Robot Locomotion", 2007.

    if nargin < 3
        params = Biped5LinkParams();
    end

    % Extract parameters
    g  = params.g;
    L0 = params.L0; L1 = params.L1; L2 = params.L2; L3 = params.L3; L4 = params.L4;
    c0 = params.c0; c1 = params.c1; c2 = params.c2; c3 = params.c3; c4 = params.c4;
    m0 = params.m0; m1 = params.m1; m2 = params.m2; m3 = params.m3; m4 = params.m4;
    I0 = params.I0; I1 = params.I1; I2 = params.I2; I3 = params.I3; I4 = params.I4;
    B  = params.B;

    th1 = q(1); th2 = q(2); th3 = q(3); th4 = q(4); th5 = q(5);
    dth1 = qdot(1); dth2 = qdot(2); dth3 = qdot(3); dth4 = qdot(4); dth5 = qdot(5);

    %% 1. Inertia Coefficients Matrix d_ij
    m_hip = m0 + m3 + m4;
    m_sw_knee = m4;

    d = zeros(5, 5);
    
    % Diagonal terms
    d(1,1) = I1 + m1 * c1^2 + (m2 + m_hip) * L1^2;
    d(2,2) = I2 + m2 * c2^2 + m_hip * L2^2;
    d(3,3) = I0 + m0 * c0^2;
    d(4,4) = I3 + m3 * c3^2 + m_sw_knee * L3^2;
    d(5,5) = I4 + m4 * c4^2;

    % Off-diagonal terms (cross-coupling)
    d(1,2) = (m2 * c2 + m_hip * L2) * L1;
    d(1,3) = m0 * c0 * L1;
    d(1,4) = -(m3 * c3 + m4 * L3) * L1;
    d(1,5) = -m4 * c4 * L1;

    d(2,3) = m0 * c0 * L2;
    d(2,4) = -(m3 * c3 + m4 * L3) * L2;
    d(2,5) = -m4 * c4 * L2;

    d(3,4) = 0;
    d(3,5) = 0;

    d(4,5) = m4 * c4 * L3;

    % Symmetrize d matrix
    for i = 1:5
        for j = (i+1):5
            d(j,i) = d(i,j);
        end
    end

    %% 2. Mass/Inertia Matrix M(q)
    M = zeros(5, 5);
    for i = 1:5
        for j = 1:5
            if i == j
                M(i,j) = d(i,i);
            else
                M(i,j) = d(i,j) * cos(q(i) - q(j));
            end
        end
    end

    %% 3. Coriolis and Centrifugal Forces Vector C_qdot
    % [C(q, qdot)*qdot]_i = sum_{j=1}^5 d_ij * sin(q_i - q_j) * qdot_j^2
    C_qdot = zeros(5, 1);
    for i = 1:5
        sum_term = 0;
        for j = 1:5
            if i ~= j
                sum_term = sum_term + d(i,j) * sin(q(i) - q(j)) * qdot(j)^2;
            end
        end
        C_qdot(i) = sum_term;
    end

    %% 4. Gravity Vector G(q)
    % G_i(q) = dV/d(q_i)
    G = zeros(5, 1);
    G(1) = -g * (m1 * c1 + (m2 + m_hip) * L1) * sin(th1);
    G(2) = -g * (m2 * c2 + m_hip * L2) * sin(th2);
    G(3) = -g * (m0 * c0) * sin(th3);
    G(4) =  g * (m3 * c3 + m4 * L3) * sin(th4);
    G(5) =  g * (m4 * c4) * sin(th5);

    %% 5. Kinematics (Joint Positions, CoMs, Swing Foot, Jacobians)
    if nargout >= 5
        kin = struct();
        
        % Joint Positions (Stance foot is at [0; 0])
        kin.p_stance_foot = [0; 0];
        kin.p_stance_knee = [L1 * sin(th1); L1 * cos(th1)];
        kin.p_hip         = kin.p_stance_knee + [L2 * sin(th2); L2 * cos(th2)];
        kin.p_torso_head  = kin.p_hip + [L0 * sin(th3); L0 * cos(th3)];
        kin.p_swing_knee  = kin.p_hip - [L3 * sin(th4); L3 * cos(th4)];
        kin.p_swing_foot  = kin.p_swing_knee - [L4 * sin(th5); L4 * cos(th5)];

        % Centers of Mass of each link
        kin.p_c1 = [c1 * sin(th1); c1 * cos(th1)];
        kin.p_c2 = kin.p_stance_knee + [c2 * sin(th2); c2 * cos(th2)];
        kin.p_c0 = kin.p_hip + [c0 * sin(th3); c0 * cos(th3)];
        kin.p_c3 = kin.p_hip - [c3 * sin(th4); c3 * cos(th4)];
        kin.p_c4 = kin.p_swing_knee - [c4 * sin(th5); c4 * cos(th5)];

        % Total System Center of Mass
        kin.p_com = (m1*kin.p_c1 + m2*kin.p_c2 + m0*kin.p_c0 + m3*kin.p_c3 + m4*kin.p_c4) / params.total_mass;

        % Swing Foot Jacobian J_sw = d(p_swing_foot) / dq
        % p_sw = [L1*s1 + L2*s2 - L3*s4 - L4*s5; L1*c1 + L2*c2 - L3*c4 - L4*c5]
        kin.J_sw = [
             L1 * cos(th1),  L2 * cos(th2), 0, -L3 * cos(th4), -L4 * cos(th5);
            -L1 * sin(th1), -L2 * sin(th2), 0,  L3 * sin(th4),  L4 * sin(th5)
        ];

        % Hip Jacobian
        kin.J_hip = [
             L1 * cos(th1),  L2 * cos(th2), 0, 0, 0;
            -L1 * sin(th1), -L2 * sin(th2), 0, 0, 0
        ];

        % Center of Mass Jacobian J_com
        kin.J_com = (m1*[c1*cos(th1), 0, 0, 0, 0; -c1*sin(th1), 0, 0, 0, 0] + ...
                     m2*[L1*cos(th1), c2*cos(th2), 0, 0, 0; -L1*sin(th1), -c2*sin(th2), 0, 0, 0] + ...
                     m0*[L1*cos(th1), L2*cos(th2), c0*cos(th3), 0, 0; -L1*sin(th1), -L2*sin(th2), -c0*sin(th3), 0, 0] + ...
                     m3*[L1*cos(th1), L2*cos(th2), 0, -c3*cos(th4), 0; -L1*sin(th1), -L2*sin(th2), 0, c3*sin(th4), 0] + ...
                     m4*[L1*cos(th1), L2*cos(th2), 0, -L3*cos(th4), -c4*cos(th5); -L1*sin(th1), -L2*sin(th2), 0, L3*sin(th4), c4*sin(th5)]) / params.total_mass;

        kin.v_com = kin.J_com * qdot;
        kin.v_swing_foot = kin.J_sw * qdot;
    end
end

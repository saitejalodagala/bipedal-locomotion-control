function [q_plus, qdot_plus, delta_F, step_length] = ImpactDynamics(q_minus, qdot_minus, params)
% IMPACTDYNAMICS Computes the discrete heel-strike impact map and coordinate
% relabeling for a 5-link planar biped.
%
% Theoretical Formulation:
%   At impact, the swing foot strikes the ground rigidly. An impulse delta_F
%   acts at the contact point. The governing algebraic-differential equations:
%
%   [ M(q^-)     -J_sw(q^-)' ] [  qdot_post  ] = [ M(q^-)*qdot_minus ]
%   [ J_sw(q^-)       0      ] [   delta_F   ]   [        0          ]
%
%   Followed by coordinate relabeling (swapping stance and swing legs):
%   q^+    = R * q^-
%   qdot^+ = R * qdot_post
%
% Inputs:
%   q_minus    - 5x1 Pre-impact joint coordinates [theta1; theta2; theta3; theta4; theta5]
%   qdot_minus - 5x1 Pre-impact joint velocities
%   params     - Struct from Biped5LinkParams()
%
% Outputs:
%   q_plus      - 5x1 Post-impact joint coordinates (relabeled)
%   qdot_plus   - 5x1 Post-impact joint velocities (relabeled)
%   delta_F     - 2x1 Ground contact impulse vector [Fx; Fy]
%   step_length - Distance traversed during the step

    if nargin < 3
        params = Biped5LinkParams();
    end

    % Evaluate pre-impact dynamics and kinematics
    [M, ~, ~, ~, kin] = LagrangeBipedDynamics(q_minus, qdot_minus, params);
    J_sw = kin.J_sw;

    % Build KKT impact system
    KKT_matrix = [
        M,      -J_sw';
        J_sw,    zeros(2, 2)
    ];

    rhs = [
        M * qdot_minus;
        zeros(2, 1)
    ];

    % Solve for post-impact velocity (pre-relabeling) and impact impulse
    solution = KKT_matrix \ rhs;
    qdot_post = solution(1:5);
    delta_F   = solution(6:7);

    % Leg Swapping Matrix R (relabeling coordinates)
    % Stance leg <---> Swing leg
    R = [
        0, 0, 0, 0, 1;   % new theta1 = old theta5
        0, 0, 0, 1, 0;   % new theta2 = old theta4
        0, 0, 1, 0, 0;   % new theta3 = old theta3 (torso)
        0, 1, 0, 0, 0;   % new theta4 = old theta2
        1, 0, 0, 0, 0    % new theta5 = old theta1
    ];

    % Post-impact relabeled states
    q_plus    = R * q_minus;
    qdot_plus = R * qdot_post;

    % Step length traversed (swing foot position relative to stance foot)
    step_length = kin.p_swing_foot(1);
end

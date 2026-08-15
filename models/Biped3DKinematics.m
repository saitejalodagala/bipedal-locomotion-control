function biped = Biped3DKinematics(params)
% BIPED3DKINEMATICS Forward and Inverse Kinematics engine for a 12-DOF 3D Biped.
%
% Robot Kinematic Structure (6 DOF per leg):
%   - Hip Yaw   (rot around Z)
%   - Hip Roll  (rot around X)
%   - Hip Pitch (rot around Y)
%   - Knee Pitch(rot around Y)
%   - Ankle Pitch (rot around Y)
%   - Ankle Roll  (rot around X)
%
% Coordinate Frame:
%   +X: Forward (Sagittal)
%   +Y: Left (Coronal)
%   +Z: Upward (Vertical)

    if nargin < 1 || isempty(params)
        params = struct();
        params.L_torso  = 0.40;  % Torso height
        params.D_hip    = 0.10;  % Half hip separation
        params.L_thigh  = 0.35;  % Thigh length
        params.L_shank  = 0.35;  % Shank length
        params.L_ankle  = 0.05;  % Ankle height from sole
        params.foot_L   = 0.20;  % Foot length
        params.foot_W   = 0.10;  % Foot width
    end

    biped = struct();
    biped.params = params;

    %% Function handle assignments
    biped.solveLegIK = @(p_waist, R_waist, p_foot, R_foot, is_left) ...
        solveLegIK_internal(p_waist, R_waist, p_foot, R_foot, is_left, params);
        
    biped.solveFullIK = @(p_waist, R_waist, p_lfoot, R_lfoot, p_rfoot, R_rfoot) ...
        solveFullIK_internal(p_waist, R_waist, p_lfoot, R_lfoot, p_rfoot, R_rfoot, params);
        
    biped.forwardKinematics = @(p_waist, R_waist, q_left, q_right) ...
        forwardKinematics_internal(p_waist, R_waist, q_left, q_right, params);
end

%% ========================================================================
%  INTERNAL INVERSE KINEMATICS SOLVER (Single Leg, 6 DOF)
% ========================================================================
function [q, success] = solveLegIK_internal(p_waist, R_waist, p_foot, R_foot, is_left, params)
    % is_left: +1 for left leg, -1 for right leg
    side_sign = sign(is_left);
    if side_sign == 0, side_sign = 1; end

    L_thigh = params.L_thigh;
    L_shank = params.L_shank;
    L_ankle = params.L_ankle;
    D_hip   = params.D_hip;

    % 1. Hip joint origin in world frame
    p_hip_world = p_waist + R_waist * [0; side_sign * D_hip; 0];

    % 2. Ankle joint origin in world frame
    p_ankle_world = p_foot + R_foot * [0; 0; L_ankle];

    % 3. Leg vector from Hip to Ankle in Waist frame
    r = R_waist' * (p_ankle_world - p_hip_world);
    dist = norm(r);

    % Reachability check
    max_reach = L_thigh + L_shank - 1e-4;
    min_reach = abs(L_thigh - L_shank) + 1e-4;
    
    if dist > max_reach
        r = r * (max_reach / dist);
        dist = max_reach;
        success = false;
    elseif dist < min_reach
        r = r * (min_reach / dist);
        dist = min_reach;
        success = false;
    else
        success = true;
    end

    % 4. Knee Pitch angle (q4) via Law of Cosines
    % Interior angle beta: cos(beta) = (L_thigh^2 + L_shank^2 - dist^2) / (2 * L_thigh * L_shank)
    % Flexion angle q_knee = pi - beta
    cos_interior = (L_thigh^2 + L_shank^2 - dist^2) / (2 * L_thigh * L_shank);
    cos_interior = max(min(cos_interior, 1.0), -1.0);
    q_knee = pi - acos(cos_interior); % Flexion angle (0 = straight leg)

    % 5. Ankle Pitch & Roll
    % Angle between leg vector and thigh
    cos_thigh = (L_thigh^2 + dist^2 - L_shank^2) / (2 * L_thigh * dist);
    cos_thigh = max(min(cos_thigh, 1.0), -1.0);
    alpha = acos(cos_thigh);

    % Target rotation from waist to foot
    R_wf = R_waist' * R_foot;

    % Ankle angles from foot orientation and leg vector
    q_ankle_pitch = -atan2(r(1), -r(3)) - alpha;
    q_ankle_roll  = atan2(r(2), -r(3));

    % Construct Ankle & Knee rotation matrices
    R_ankle = rotx(q_ankle_roll) * roty(q_ankle_pitch);
    R_knee  = roty(q_knee);

    % Hip rotation matrix
    R_hip = R_wf * (R_knee * R_ankle)';

    % Extract Hip Yaw, Roll, Pitch (ZYX sequence)
    q_hip_yaw   = atan2(-R_hip(1,2), R_hip(2,2));
    q_hip_roll  = atan2(R_hip(3,2), sqrt(R_hip(1,2)^2 + R_hip(2,2)^2));
    q_hip_pitch = atan2(-R_hip(3,1), R_hip(3,3));

    q = [q_hip_yaw; q_hip_roll; q_hip_pitch; q_knee; q_ankle_pitch; q_ankle_roll];
end

%% ========================================================================
%  FULL BODY INVERSE KINEMATICS (12 DOF)
% ========================================================================
function [q_all, success] = solveFullIK_internal(p_waist, R_waist, p_lfoot, R_lfoot, p_rfoot, R_rfoot, params)
    [q_left,  succ_L] = solveLegIK_internal(p_waist, R_waist, p_lfoot, R_lfoot,  1, params);
    [q_right, succ_R] = solveLegIK_internal(p_waist, R_waist, p_rfoot, R_rfoot, -1, params);
    q_all = [q_left; q_right];
    success = succ_L && succ_R;
end

%% ========================================================================
%  FORWARD KINEMATICS FOR 3D RENDERING
% ========================================================================
function fk = forwardKinematics_internal(p_waist, R_waist, q_left, q_right, params)
    L_thigh = params.L_thigh;
    L_shank = params.L_shank;
    L_ankle = params.L_ankle;
    D_hip   = params.D_hip;
    L_torso = params.L_torso;

    fk = struct();
    fk.waist = p_waist;
    fk.head  = p_waist + R_waist * [0; 0; L_torso];

    % Left Leg Chain
    fk.l_hip = p_waist + R_waist * [0; D_hip; 0];
    R_l_hip = R_waist * rotz(q_left(1)) * rotx(q_left(2)) * roty(q_left(3));
    fk.l_knee = fk.l_hip + R_l_hip * [0; 0; -L_thigh];
    
    R_l_knee = R_l_hip * roty(q_left(4));
    fk.l_ankle = fk.l_knee + R_l_knee * [0; 0; -L_shank];
    
    R_l_ankle = R_l_knee * roty(q_left(5)) * rotx(q_left(6));
    fk.l_foot = fk.l_ankle + R_l_ankle * [0; 0; -L_ankle];
    fk.R_l_foot = R_l_ankle;

    % Right Leg Chain
    fk.r_hip = p_waist + R_waist * [0; -D_hip; 0];
    R_r_hip = R_waist * rotz(q_right(1)) * rotx(q_right(2)) * roty(q_right(3));
    fk.r_knee = fk.r_hip + R_r_hip * [0; 0; -L_thigh];
    
    R_r_knee = R_r_hip * roty(q_right(4));
    fk.r_ankle = fk.r_knee + R_r_knee * [0; 0; -L_shank];
    
    R_r_ankle = R_r_knee * roty(q_right(5)) * rotx(q_right(6));
    fk.r_foot = fk.r_ankle + R_r_ankle * [0; 0; -L_ankle];
    fk.R_r_foot = R_r_ankle;
end

%% Helper Rotation Matrices
function Rx = rotx(ang)
    c = cos(ang); s = sin(ang);
    Rx = [1, 0, 0; 0, c, -s; 0, s, c];
end

function Ry = roty(ang)
    c = cos(ang); s = sin(ang);
    Ry = [c, 0, s; 0, 1, 0; -s, 0, c];
end

function Rz = rotz(ang)
    c = cos(ang); s = sin(ang);
    Rz = [c, -s, 0; s, c, 0; 0, 0, 1];
end

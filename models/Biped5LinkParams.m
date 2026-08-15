function params = Biped5LinkParams()
% BIPED5LINKPARAMS Physical and kinematic parameters of a 5-link planar biped.
%
% Robot structure:
% - Torso (link 0): Center of body
% - Stance leg: Shank (link 1), Thigh (link 2)
% - Swing leg: Thigh (link 3), Shank (link 4)
%
% Coordinates:
% q = [theta1; theta2; theta3; theta4; theta5] (absolute angles w.r.t vertical)
%
% Reference: Westervelt, Grizzle, Chevallereau, Choi, Morris (2007)
% "Feedback Control of Dynamic Bipedal Robot Locomotion"

    params = struct();
    
    %% Gravity
    params.g = 9.81; % m/s^2
    
    %% Link Lengths [m]
    params.L0 = 0.50; % Torso length
    params.L1 = 0.40; % Stance shank length
    params.L2 = 0.40; % Stance thigh length
    params.L3 = 0.40; % Swing thigh length
    params.L4 = 0.40; % Swing shank length
    
    %% Center of Mass Offsets from Proximal Joints [m]
    params.c0 = 0.20; % Torso CoM distance from hip
    params.c1 = 0.16; % Stance shank CoM distance from ankle
    params.c2 = 0.16; % Stance thigh CoM distance from knee
    params.c3 = 0.16; % Swing thigh CoM distance from hip
    params.c4 = 0.16; % Swing shank CoM distance from knee
    
    %% Link Masses [kg]
    params.m0 = 20.0; % Torso mass
    params.m1 = 3.2;  % Stance shank mass
    params.m2 = 6.8;  % Stance thigh mass
    params.m3 = 6.8;  % Swing thigh mass
    params.m4 = 3.2;  % Swing shank mass
    
    %% Moments of Inertia about CoM [kg*m^2]
    params.I0 = 2.22; % Torso inertia
    params.I1 = 0.04; % Stance shank inertia
    params.I2 = 0.09; % Stance thigh inertia
    params.I3 = 0.09; % Swing thigh inertia
    params.I4 = 0.04; % Swing shank inertia
    
    %% Total Mass & Height
    params.total_mass = params.m0 + params.m1 + params.m2 + params.m3 + params.m4;
    params.total_height = params.L1 + params.L2 + params.L0;
    
    %% Actuation Matrix B (mapping 4 joint torques to 5 generalized coordinates)
    % u = [u_stance_knee; u_stance_hip; u_swing_hip; u_swing_knee]
    % q_rel = [theta2 - theta1; theta3 - theta2; theta4 - theta3; theta5 - theta4]
    params.B = [
        -1,  0,  0,  0;  % theta1 (stance shank)
         1, -1,  0,  0;  % theta2 (stance thigh)
         0,  1, -1,  0;  % theta3 (torso)
         0,  0,  1, -1;  % theta4 (swing thigh)
         0,  0,  0,  1   % theta5 (swing shank)
    ];

    %% Joint Torque Limits [N*m]
    params.torque_max = 120.0; % Max peak torque per joint
    params.torque_cont = 80.0; % Continuous rated torque
    
    %% Default Control Gains
    params.Kp = 400.0; % Proportional gain
    params.Kd = 40.0;  % Derivative gain
    
end

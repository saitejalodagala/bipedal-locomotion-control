function simscape_params = setup_biped_simscape()
% SETUP_BIPED_SIMSCAPE Configures physical properties, CAD geometry, and contact
% mechanics for the Simscape Multibody 3D biped robot model.
%
% Architecture:
%   - Solid bodies (Torso, Thighs, Shanks, Feet) with accurate inertias & visual meshes
%   - Revolute joint primitives with viscous damping and torque actuation
%   - Spatial Contact Force penalty model (Hunt-Crossley nonlinear spring-damper)
%     for compliant, realistic ground impact and friction forces

    % Add parent paths
    current_dir = fileparts(mfilename('fullpath'));
    project_root = fileparts(current_dir);
    addpath(genpath(project_root));

    fprintf('=== Initializing Simscape Multibody Biped Environment ===\n');

    simscape_params = struct();

    %% 1. Gravity Vector
    simscape_params.gravity = [0; 0; -9.81]; % [m/s^2] in World frame (+Z is Up)

    %% 2. Solid Body Dimensions & Inertias
    % Torso (Rectangular Prism)
    simscape_params.torso = struct(...
        'dim',     [0.20, 0.25, 0.50], ... % [Length, Width, Height] in m
        'mass',    20.0, ...                % kg
        'inertia', [2.22, 2.22, 0.40], ...  % [Ixx, Iyy, Izz] kg*m^2
        'color',   [0.25, 0.28, 0.35] ...   % Charcoal Slate
    );

    % Thighs (Left & Right Cylinders)
    simscape_params.thigh = struct(...
        'radius',  0.045, ...               % m
        'length',  0.40, ...                % m
        'mass',    6.8, ...                 % kg
        'inertia', [0.09, 0.09, 0.007], ... % kg*m^2
        'color_L', [0.20, 0.50, 0.90], ...  % Sky Blue
        'color_R', [0.90, 0.25, 0.35] ...   % Crimson
    );

    % Shanks (Left & Right Cylinders)
    simscape_params.shank = struct(...
        'radius',  0.038, ...               % m
        'length',  0.40, ...                % m
        'mass',    3.2, ...                 % kg
        'inertia', [0.04, 0.04, 0.003], ... % kg*m^2
        'color_L', [0.15, 0.40, 0.80], ...
        'color_R', [0.80, 0.20, 0.30] ...
    );

    % Feet (Soles)
    simscape_params.foot = struct(...
        'dim',     [0.20, 0.10, 0.04], ...  % [Length, Width, Thickness] in m
        'mass',    1.0, ...                 % kg
        'inertia', [0.002, 0.004, 0.005], ...
        'color',   [0.10, 0.10, 0.15] ...
    );

    % Ground Plane Solid
    simscape_params.ground = struct(...
        'dim',   [30.0, 4.0, 0.20], ...     % Large runway
        'color', [0.85, 0.88, 0.92] ...
    );

    %% 3. Joint Damping & Internal Mechanics
    simscape_params.joint_damping = 0.5;   % [N*m*s/rad] Viscous damping
    simscape_params.joint_friction = 0.1;  % [N*m] Coulomb friction

    %% 4. Spatial Ground Contact Model (Hunt-Crossley & Coulomb Friction)
    % Normal Force: Fn = kn * delta^1.5 + dn * delta_dot * delta^1.5
    % Tangential Friction Force: Ft = mu * Fn * tanh(v_tan / v_trans)
    simscape_params.contact = struct(...
        'kn',      1.5e5, ... % Normal stiffness [N/m^1.5]
        'dn',      2.0e3, ... % Normal damping [N*s/m^2.5]
        'mu_s',    0.85,  ... % Static friction coefficient
        'mu_k',    0.70,  ... % Dynamic / Kinetic friction coefficient
        'v_trans', 0.01   ... % Friction velocity threshold [m/s]
    );

    % Export to Base Workspace for Simscape block mask evaluation
    assignin('base', 'simscape_params', simscape_params);
    assignin('base', 'mech_gravity', simscape_params.gravity);

    fprintf('  [OK] Exported Simscape parameters & contact mechanics to Base Workspace.\n');
end

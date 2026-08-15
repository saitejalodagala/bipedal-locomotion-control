function gait = BezierGaitGenerator(alpha_matrix, theta_plus, theta_minus)
% BEZIERGAITGENERATOR Evaluates 5th-order Bézier polynomials for Hybrid Zero
% Dynamics (HZD) virtual constraint locomotion planning.
%
% Formulation:
%   s(theta) = (theta - theta_plus) / (theta_minus - theta_plus), s in [0, 1]
%   hd(s) = sum_{k=0}^M alpha_k * B_{k,M}(s)
%   where B_{k,M}(s) = (M! / (k!*(M-k)!)) * s^k * (1 - s)^(M - k)
%
% Outputs controlled:
%   h0(q) = [q_stance_knee; q_torso; q_swing_hip; q_swing_knee] (4 controlled outputs)
%
% Inputs:
%   alpha_matrix - 4x(M+1) Matrix of Bézier control points
%   theta_plus   - Phasing variable at beginning of step (post-impact)
%   theta_minus  - Phasing variable at end of step (pre-impact)

    if nargin < 1 || isempty(alpha_matrix)
        % Default 5th-order Bézier coefficients for periodic walking limit cycle
        % Rows: [stance_knee; torso; swing_hip; swing_knee]
        % Columns: control points from s=0 to s=1 (M = 5)
        alpha_matrix = [
             0.02,  0.05,  0.08,  0.06,  0.03,  0.02;  % Stance knee (near straight)
            -0.08, -0.07, -0.06, -0.06, -0.07, -0.08;  % Torso angle (slight forward lean)
             0.35,  0.20,  0.00, -0.20, -0.32, -0.38;  % Swing hip angle
             0.05,  0.50,  0.75,  0.60,  0.20,  0.02   % Swing knee (flexion for ground clearance then extension)
        ];
    end

    if nargin < 2 || isempty(theta_plus),  theta_plus  = -0.15; end
    if nargin < 3 || isempty(theta_minus), theta_minus =  0.15; end

    gait = struct();
    gait.alpha = alpha_matrix;
    gait.theta_plus  = theta_plus;
    gait.theta_minus = theta_minus;
    gait.delta_theta = theta_minus - theta_plus;
    gait.M = size(alpha_matrix, 2) - 1; % Degree of Bézier polynomial (e.g. 5)

    % Controlled outputs selection matrix H0 (mapping q to 4 controlled variables)
    % q = [th1; th2; th3; th4; th5]
    % 1: stance knee = th2 - th1
    % 2: torso = th3
    % 3: swing hip = th4 - th3
    % 4: swing knee = th5 - th4
    gait.H0 = [
        -1,  1,  0,  0,  0;
         0,  0,  1,  0,  0;
         0,  0, -1,  1,  0;
         0,  0,  0, -1,  1
    ];

    % Continuous phasing variable selector c_theta (e.g. stance leg angle)
    % theta(q) = -th1 (or stance leg virtual slope)
    gait.c_theta = [-1, 0, 0, 0, 0];

    %% Function handles to evaluate Bézier values and derivatives
    gait.evaluate = @(theta) evaluateBezier_internal(gait, theta);
end

%% ========================================================================
%  INTERNAL EVALUATION FUNCTION
% ========================================================================
function [hd, dhd_dth, d2hd_dth2, s] = evaluateBezier_internal(gait, theta)
    alpha = gait.alpha;
    th_p  = gait.theta_plus;
    d_th  = gait.delta_theta;
    M     = gait.M;

    % Normalized gait phase s in [0, 1]
    s = (theta - th_p) / d_th;
    s = max(min(s, 1.0), 0.0);

    % Pre-allocate outputs
    n_outputs = size(alpha, 1);
    hd        = zeros(n_outputs, 1);
    dhd_ds    = zeros(n_outputs, 1);
    d2hd_ds2  = zeros(n_outputs, 1);

    % Compute Bernstein basis polynomials
    for k = 0:M
        nchoosek_val = nchoosek(M, k);
        b_k = nchoosek_val * (s^k) * ((1 - s)^(M - k));
        hd = hd + alpha(:, k+1) * b_k;
    end

    % First derivative w.r.t s
    for k = 0:(M-1)
        nchoosek_val = nchoosek(M-1, k);
        b_k1 = nchoosek_val * (s^k) * ((1 - s)^(M - 1 - k));
        dhd_ds = dhd_ds + M * (alpha(:, k+2) - alpha(:, k+1)) * b_k1;
    end

    % Second derivative w.r.t s
    for k = 0:(M-2)
        nchoosek_val = nchoosek(M-2, k);
        b_k2 = nchoosek_val * (s^k) * ((1 - s)^(M - 2 - k));
        d2hd_ds2 = d2hd_ds2 + M * (M - 1) * (alpha(:, k+3) - 2*alpha(:, k+2) + alpha(:, k+1)) * b_k2;
    end

    % Chain rule: d/dtheta = (1 / delta_theta) * d/ds
    dhd_dth   = dhd_ds / d_th;
    d2hd_dth2 = d2hd_ds2 / (d_th^2);
end

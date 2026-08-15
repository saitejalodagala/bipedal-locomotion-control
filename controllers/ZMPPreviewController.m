function controller = ZMPPreviewController(lipm, N_preview, Qe, R, Qx)
% ZMPPREVIEWCONTROLLER Designs and computes the optimal discrete ZMP Preview Controller
% (Kajita et al., 2003) for linear inverted pendulum biped locomotion.
%
% Cost Function to Minimize:
%   J = sum_{j=k}^inf [ Qe*(p_j - p_ref_j)^2 + Delta_x_j'*Qx*Delta_x_j + R*Delta_u_j^2 ]
%
% Control Law:
%   u(k) = -Gi * sum_{i=0}^k (p_i - p_ref_i) - Gx * x(k) - sum_{j=1}^N Gp(j) * p_ref(k+j)
%
% Inputs:
%   lipm      - Struct from LIPM_3D()
%   N_preview - Number of future preview steps (default: 320, ~1.6 sec)
%   Qe        - Tracking error weight (default: 1.0)
%   R         - Control effort jerk weight (default: 1e-6)
%   Qx        - State increment weight 3x3 (default: zeros(3,3))
%
% Outputs:
%   controller - Struct containing gains Gi, Gx, Gp, and preview execution methods.

    if nargin < 2 || isempty(N_preview), N_preview = 320; end
    if nargin < 3 || isempty(Qe),        Qe = 1.0; end
    if nargin < 4 || isempty(R),         R = 1.0e-6; end
    if nargin < 5 || isempty(Qx),        Qx = zeros(3,3); end

    A = lipm.A;
    B = lipm.B;
    C = lipm.C;

    %% 1. Construct Augmented State-Space System
    % Augmented state: x_tilde = [e; Delta_x] = [p - p_ref; x_k - x_{k-1}]
    A_tilde = [
        1,          C * A;
        zeros(3,1), A
    ];

    B_tilde = [
        C * B;
        B
    ];

    C_tilde = [1, zeros(1, 3)];

    % Augmented Weighting Matrix
    Q_tilde = [
        Qe,         zeros(1, 3);
        zeros(3,1), Qx
    ];

    %% 2. Solve Discrete Algebraic Riccati Equation (DARE)
    % A_tilde'*P*A_tilde - P - A_tilde'*P*B_tilde*inv(R + B_tilde'*P*B_tilde)*B_tilde'*P*A_tilde + Q_tilde = 0
    P = solve_dare_internal(A_tilde, B_tilde, Q_tilde, R);

    %% 3. Compute Preview Controller Gains
    % Kalman / LQR Gain
    K_factor = (R + B_tilde' * P * B_tilde) \ B_tilde' * P;

    % Feedback Gain on Tracking Error Integral
    Gi = K_factor * [1; zeros(3, 1)];

    % State Feedback Gain on [pos; vel; acc]
    Gx = K_factor * [C * A; A];

    % Closed-loop State Transition Matrix: A_cl = A_tilde - B_tilde * K_factor * A_tilde
    A_cl = A_tilde - B_tilde * (K_factor * A_tilde);

    % Preview Gains Gp(j) for j = 1 to N_preview
    Gp = zeros(1, N_preview);
    Gp_matrix = -(R + B_tilde' * P * B_tilde) \ B_tilde';
    
    % X_p recursion: X_p(1) = -A_cl' * P * [1; 0; 0; 0]
    X_p = -A_cl' * P * [1; zeros(3, 1)];
    Gp(1) = Gp_matrix * [1; zeros(3, 1)];

    current_A_cl_T = eye(4);
    for j = 1:N_preview
        Gp(j) = Gp_matrix * current_A_cl_T * P * [-1; zeros(3, 1)];
        current_A_cl_T = current_A_cl_T * A_cl';
    end

    %% Package controller object
    controller = struct();
    controller.lipm = lipm;
    controller.N_preview = N_preview;
    controller.Gi = Gi;
    controller.Gx = Gx;
    controller.Gp = Gp;
    controller.P  = P;
    controller.Qe = Qe;
    controller.R  = R;

    % Method to compute single-step control input given current state and future preview
    controller.computeInput = @(state, err_integral, future_p_ref) ...
        -Gi * err_integral - Gx * state - Gp * future_p_ref(1:N_preview);
end

%% ========================================================================
%  STANDALONE DISCRETE ALGEBRAIC RICCATI EQUATION (DARE) SOLVER
%  (Structure-Preserving Doubling Algorithm - SDA / Newton Iteration)
%  Runs without requiring the MATLAB Control System Toolbox.
% ========================================================================
function P = solve_dare_internal(A, B, Q, R)
    % Try built-in dare if available
    if exist('dare', 'file') == 2
        try
            P = dare(A, B, Q, R);
            return;
        catch
            % Fallback to custom SDA solver
        end
    end

    % Structure-Preserving Doubling Algorithm (SDA) for DARE
    n = size(A, 1);
    m = size(B, 2);

    G = B * (R \ B');
    H = Q;
    A_k = A;
    G_k = G;
    H_k = H;

    tol = 1e-12;
    max_iter = 150;

    for iter = 1:max_iter
        I_plus_GH = eye(n) + G_k * H_k;
        
        % Solve linear systems for next doubling step
        W = I_plus_GH \ A_k;
        V = (eye(n) + H_k * G_k) \ (A_k');

        A_next = A_k * W;
        G_next = G_k + A_k * G_k * (I_plus_GH' \ (A_k'));
        H_next = H_k + V * H_k * A_k;

        diff = norm(H_next - H_k, 'fro') / (1 + norm(H_next, 'fro'));
        A_k = A_next;
        G_k = G_next;
        H_k = H_next;

        if diff < tol
            break;
        end
    end
    P = (H_k + H_k') / 2; % Ensure symmetry
end

function poincare_results = poincare_stability_analysis(x_star, params, delta)
% POINCARE_STABILITY_ANALYSIS Evaluates orbital limit-cycle stability of a 5-link
% planar biped using the Poincaré return map and Monodromy matrix eigenvalues.
%
% Theoretical Foundation (Grizzle et al., Westervelt et al.):
%   Poincaré Map: P(x) maps post-impact state x_k -> x_{k+1} after one complete step.
%   A periodic gait satisfies the fixed-point condition: x^* = P(x^*)
%   Local orbital stability is governed by the eigenvalues of the Jacobian:
%     J = dP/dx |_{x^*}
%   Stability Criterion:
%     max |lambda_i(J)| < 1.0  <=>  Asymptotically Stable Periodic Limit Cycle
%
% Inputs:
%   x_star - 10x1 Fixed point state [q_star; qdot_star] (post-impact)
%   params - Robot parameter struct from Biped5LinkParams()
%   delta  - Perturbation step for numerical differentiation (default: 1e-4)
%
% Outputs:
%   poincare_results - Struct with Jacobian J, eigenvalues, spectral radius, and stability verdict.

    if nargin < 2 || isempty(params), params = Biped5LinkParams(); end
    if nargin < 3 || isempty(delta),  delta  = 1e-4;               end

    % Default periodic fixed point if none provided
    if nargin < 1 || isempty(x_star)
        q_star    = [-0.15; 0.12; -0.07; 0.28; 0.32];
        qdot_star = [0.85; 0.50; -0.05; -1.20; -1.50];
        x_star    = [q_star; qdot_star];
    end

    n_states = length(x_star);
    gait = BezierGaitGenerator();

    fprintf('=== Computing Poincaré Return Map & Monodromy Matrix (dim = %d) ===\n', n_states);

    % 1. Evaluate nominal single-step return map P(x^*)
    fprintf('  Evaluating nominal one-step return map P(x^*)...\n');
    [x_next_nom, succ_nom, step_len_nom, step_time_nom] = single_step_return_map(x_star, gait, params);

    fixed_point_error = norm(x_next_nom - x_star);
    fprintf('  Fixed point residual ||P(x^*) - x^*|| = %.6e\n', fixed_point_error);

    % 2. Compute Numerical Jacobian J = dP/dx via Central Finite Differences
    J = zeros(n_states, n_states);

    for j = 1:n_states
        e_j = zeros(n_states, 1);
        e_j(j) = 1.0;

        % Positive perturbation
        x_plus = x_star + delta * e_j;
        [Px_plus, ~, ~, ~] = single_step_return_map(x_plus, gait, params);

        % Negative perturbation
        x_minus = x_star - delta * e_j;
        [Px_minus, ~, ~, ~] = single_step_return_map(x_minus, gait, params);

        % Central difference
        J(:, j) = (Px_plus - Px_minus) / (2 * delta);
        fprintf('  Computed column %2d / %2d of Poincaré Jacobian...\n', j, n_states);
    end

    % 3. Eigenvalue Decomposition
    eigenvalues = eig(J);
    magnitudes  = abs(eigenvalues);
    [max_mag, idx_max] = max(magnitudes);

    % 4. Stability Evaluation
    is_stable = (max_mag < 1.0);

    fprintf('\n=======================================================\n');
    fprintf('           POINCARÉ STABILITY ANALYSIS RESULTS          \n');
    fprintf('=======================================================\n');
    fprintf('  Spectral Radius (Max Eigenvalue Magnitude): %.4f\n', max_mag);
    fprintf('  Dominant Eigenvalue: %.4f + %.4fi\n', real(eigenvalues(idx_max)), imag(eigenvalues(idx_max)));
    
    if is_stable
        fprintf('  >> VERDICT: ASYMPTOTICALLY ORBITALLY STABLE GAIT (max |lambda| < 1.0) <<\n');
    else
        fprintf('  >> VERDICT: UNSTABLE OR DIVERGENT GAIT (max |lambda| >= 1.0) <<\n');
    end
    fprintf('-------------------------------------------------------\n');
    fprintf('  Full Eigenvalue Spectrum:\n');
    for i = 1:n_states
        fprintf('    lambda_%-2d = %8.4f %c %8.4fi  (|lambda| = %.4f)\n', ...
                i, real(eigenvalues(i)), ...
                char(43 + 2*(imag(eigenvalues(i)) < 0)), abs(imag(eigenvalues(i))), ...
                magnitudes(i));
    end
    fprintf('=======================================================\n\n');

    poincare_results = struct();
    poincare_results.x_star            = x_star;
    poincare_results.P_x_star          = x_next_nom;
    poincare_results.fixed_point_error = fixed_point_error;
    poincare_results.Jacobian          = J;
    poincare_results.eigenvalues       = eigenvalues;
    poincare_results.spectral_radius   = max_mag;
    poincare_results.is_stable         = is_stable;
    poincare_results.step_length       = step_len_nom;
    poincare_results.step_time         = step_time_nom;
end

%% ========================================================================
%  SINGLE-STEP POINCARÉ EVALUATION (SSP + IMPACT)
% ========================================================================
function [x_post_impact, success, step_len, step_time] = single_step_return_map(x0, gait, params)
    ode_options = odeset('RelTol', 1e-6, 'AbsTol', 1e-8, ...
                         'Events', @(t, x) impact_event_internal(t, x, params));
    
    t_span = [0, 1.5];
    [t_step, x_step, te, xe, ie] = ode45(@(t, x) biped_ssp_deriv(t, x, gait, params), t_span, x0, ode_options);

    if isempty(te)
        % No impact occurred within timeout
        x_post_impact = x_step(end, :)';
        success = false;
        step_len = 0;
        step_time = t_step(end);
        return;
    end

    % Pre-impact state
    q_minus    = xe(1:5)';
    qdot_minus = xe(6:10)';

    % Discrete impact map
    [q_plus, qdot_plus, ~, step_len] = ImpactDynamics(q_minus, qdot_minus, params);

    x_post_impact = [q_plus; qdot_plus];
    success = true;
    step_time = te(1);
end

function xdot = biped_ssp_deriv(t, x, gait, params)
    q    = x(1:5);
    qdot = x(6:10);

    theta = gait.c_theta * q;
    [hd, dhd_dth, d2hd_dth2, ~] = gait.evaluate(theta);
    
    [u, ~, ~, ~] = FeedbackLinearization(q, qdot, gait.H0, hd, dhd_dth, d2hd_dth2, gait.c_theta, params);
    [M, C_qdot, G, B] = LagrangeBipedDynamics(q, qdot, params);

    qddot = M \ (B * u - C_qdot - G);
    xdot  = [qdot; qddot];
end

function [value, isterminal, direction] = impact_event_internal(t, x, params)
    q    = x(1:5);
    qdot = x(6:10);
    [~, ~, ~, ~, kin] = LagrangeBipedDynamics(q, qdot, params);
    
    y_sw     = kin.p_swing_foot(2);
    y_sw_dot = kin.v_swing_foot(2);
    x_sw     = kin.p_swing_foot(1);

    value = y_sw;
    if x_sw > 0.05 && y_sw_dot < 0
        isterminal = 1;
    else
        isterminal = 0;
    end
    direction = -1;
end

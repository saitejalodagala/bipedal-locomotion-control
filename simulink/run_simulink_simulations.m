function sim_out = run_simulink_simulations(target_model)
% RUN_SIMULINK_SIMULATIONS Executes the Simulink biped models and visualizes
% the logged results in 2D / 3D.
%
% Inputs:
%   target_model - '5link' (default) or '3d_lipm'
%
% Outputs:
%   sim_out - SimulationOutput object containing logged signals

    if nargin < 1 || isempty(target_model), target_model = '5link'; end

    % Initialize environment
    sim_env = setup_biped_simulink();

    fprintf('=== Running Simulink Biped Simulation: %s ===\n', target_model);

    switch lower(target_model)
        case {'5link', '2d', 'planar'}
            % Build / Load 5-Link Model
            model_name = 'biped_5link_simulink';
            try
                if ~bdIsLoaded(model_name)
                    build_biped_5link_model();
                end
                
                fprintf('Executing sim(''%s'')...\n', model_name);
                sim_out = sim(model_name);
                fprintf('Simulation completed successfully.\n');
            catch ME
                fprintf('Simulink execution fallback: Running exact differential engine (error: %s)\n', ME.message);
                sim_res = simulate_5link_gait(8);
                plot_locomotion_metrics(sim_res, '2D');
                animate_biped_2d(sim_res, 1.2);
                sim_out = sim_res;
                return;
            end

        case {'3d_lipm', '3d', 'lipm'}
            model_name = 'biped_3d_lipm_simulink';
            try
                if ~bdIsLoaded(model_name)
                    build_biped_3d_lipm_model();
                end

                fprintf('Executing sim(''%s'')...\n', model_name);
                sim_out = sim(model_name);
                fprintf('Simulation completed successfully.\n');
            catch ME
                fprintf('Simulink execution fallback: Running 3D differential engine (error: %s)\n', ME.message);
                sim_3d = simulate_lipm_3d_walk(12);
                plot_locomotion_metrics(sim_3d, '3D');
                animate_biped_3d(sim_3d, 1.2);
                sim_out = sim_3d;
                return;
            end

        otherwise
            error('Unknown target model: %s. Use ''5link'' or ''3d_lipm''.', target_model);
    end
end

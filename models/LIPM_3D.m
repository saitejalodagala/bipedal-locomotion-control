function lipm = LIPM_3D(zc, Ts, g)
% LIPM_3D Creates and configures the 3D Linear Inverted Pendulum Model (LIPM)
% for bipedal locomotion pattern generation and ZMP preview control.
%
% Theoretical Background:
%   Assuming constant CoM height zc and zero angular momentum rate around CoM,
%   the 3D dynamics uncouple into sagittal (X) and coronal (Y) planes:
%     p_x = x - (zc/g) * x_ddot
%     p_y = y - (zc/g) * y_ddot
%
%   With jerk control input u_x = d^3(x)/dt^3:
%     d/dt [x; x_dot; x_ddot] = [0 1 0; 0 0 1; 0 0 0][x; x_dot; x_ddot] + [0; 0; 1]*u_x
%     p_x = [1 0 -zc/g] * [x; x_dot; x_ddot]
%
% Inputs:
%   zc - Constant CoM height (default: 0.70 m)
%   Ts - Discrete sampling period (default: 0.005 s)
%   g  - Gravity acceleration (default: 9.81 m/s^2)
%
% Outputs:
%   lipm - Struct containing matrices, state equations, and natural frequencies

    if nargin < 1 || isempty(zc), zc = 0.70; end
    if nargin < 2 || isempty(Ts), Ts = 0.005; end
    if nargin < 3 || isempty(g),  g  = 9.81; end

    lipm = struct();
    lipm.zc = zc;
    lipm.Ts = Ts;
    lipm.g  = g;
    lipm.omega0 = sqrt(g / zc); % Natural frequency [rad/s]

    %% Discrete-time State Space (Cart-Table model with jerk input)
    % State: X_k = [pos; vel; acc]
    % Input: u_k = jerk
    % Output: p_k = ZMP
    lipm.A = [
        1,  Ts,  Ts^2 / 2;
        0,   1,  Ts;
        0,   0,  1
    ];

    lipm.B = [
        Ts^3 / 6;
        Ts^2 / 2;
        Ts
    ];

    lipm.C = [1, 0, -zc / g];
    lipm.D = 0;

    %% Instantaneous Calculation Methods (as function handles)
    % Compute ZMP given state [pos; vel; acc]
    lipm.calcZMP = @(state) lipm.C * state;

    % Compute Capture Point (XCoM) given state [pos; vel; acc]
    lipm.calcCP  = @(state) state(1) + state(2) / lipm.omega0;

    % Continuous system matrices
    lipm.A_cont = [0, 1, 0; 0, 0, 1; 0, 0, 0];
    lipm.B_cont = [0; 0; 1];
    lipm.C_cont = [1, 0, -zc / g];
end

%% init_params.m
% =========================================================================
%  Motor Fault Detection Using Vibration Analysis with 4 kHz PWM Excitation
%  Replicated from:
%    https://wiredwhite.com/motor-fault-detection-vibration-analysis/
%
%  Author (Project Generator): Antigravity for MATLAB R2025a
%
%  Usage:
%    params = init_params('healthy', 'maxon_re65_fig');
%    params = init_params('imbalance', 'maxon_re65_fig');
%    params = init_params('bearing_wear', 'maxon_re65_fig');
%    params = init_params('healthy', 'article_text_12v');
% =========================================================================

function params = init_params(faultMode, motorMode)

if nargin < 1 || isempty(faultMode)
    faultMode = 'healthy';        % 'healthy' | 'imbalance' | 'bearing_wear' | 'both'
end
if nargin < 2 || isempty(motorMode)
    motorMode = 'maxon_re65_fig'; % 'maxon_re65_fig' (Figs 1-13) | 'article_text_12v' (Text Sec III-VI)
end

params = struct();
params.faultMode = lower(char(faultMode));
params.motorMode = lower(char(motorMode));

%% 1. Simulation & Sampling Settings
params.stopTime      = 15;          % [s] Matches Figs 2-5, 7, 10-13 (T = 15.0000)
params.sampleRate    = 10000;       % [Hz] Article Sec III: 10 kHz sampling (> 2 * 4 kHz)
params.Ts            = 1 / params.sampleRate;  % [s] 1e-4 s
params.windowSamples = 1024;        % [samples] Article Sec III: sliding window (~0.1024 s)
params.solverName    = 'ode23t';    % Best stiff solver for Simscape electromechanical models
params.pwmMode       = 'averaged';  % 'averaged' (fast & exact avg) | 'pwm' (full 4 kHz switching ripple)
if strcmpi(params.pwmMode, 'pwm')
    params.maxStep   = 1 / (20 * 4000); % [s] 1.25e-5 s to resolve 4 kHz PWM switching edges
else
    params.maxStep   = 5e-4;            % [s] Resolves 120 Hz bearing resonance (>16 pts/cycle) quickly
end

%% 2. PWM & H-Bridge Parameters (Article Sec III, VI & Fig 8)
params.pwmFreq       = 4000;        % [Hz] 4 kHz PWM switching frequency
params.modIndex      = 0.42;        % m in [0.2, 0.8] (~10 V avg on 24 V bus -> ~1700 RPM)
params.V_pwm_max     = 24;          % [V] Input voltage range corresponding to 100% duty
params.V_pwm_min     = 0;           % [V]
params.deadTime      = 1e-6;        % [s] 1 us dead-time (Article Sec III)
params.H_Ron         = 0.1;         % [Ohm] H-Bridge switch on-resistance
params.H_Goff        = 1e-5;        % [S] H-Bridge off-state conductance

%% 3. Motor Parameters
switch params.motorMode
    case 'maxon_re65_fig'
        % Exact Maxon RE_65_388985_24 (24 V PMDC) parameters from MATLAB R2025a
        % Parts.sqlite3 & Figure 8 screenshot (Maxon:RE_65_388985_24)
        params.V_bus    = 24;              % [V] Nominal DC bus voltage
        params.V_ref    = 10;              % [V] PWM reference voltage (~1700 RPM, peak I ~50.1 A, peak T ~2.69 N*m)
        params.modIndex = params.V_ref / params.V_bus;
        params.Ra       = 0.0891;          % [Ohm] Armature resistance
        params.La       = 0.031e-3;        % [H]   Armature inductance (0.031 mH)
        params.Ki       = 53.7e-3;         % [N*m/A] Torque constant (53.7 mN*m/A)
        params.Kv_rpm   = 5.62345e-3;      % [V/rpm] Back-EMF constant (5.62345 mV/rpm)
        params.Ke       = params.Kv_rpm * 60 / (2*pi); % [V/(rad/s)] ~0.0537 V/(rad/s)
        params.J_motor  = 1290e-7;         % [kg*m^2] 1290 g*cm^2 rotor inertia
        params.J_extra  = 0.02 - params.J_motor; % [kg*m^2] Added Inertia block (matches Fig 3: alpha0=134 rad/s^2, T0=2.69 N*m)
        params.J_total  = 0.02;            % [kg*m^2] Effective shaft inertia
        params.B_visc   = 1e-5;            % [N*m*s/rad] Viscous damping
        params.i_noload = 0.697;           % [A] No-load current
        params.w_noload = 4090;            % [rpm] No-load speed at 24 V
        params.R_rotor  = 0.0325;          % [m] Maxon RE 65 outer radius (65 mm diameter / 2)
        params.motorPreset = 'Maxon:RE_65_388985_24';

    case 'article_text_12v'
        % Parameters explicitly written in Article Section III & VI prose
        params.V_bus    = 12;              % [V] Typical 12 V brushed DC motor
        params.modIndex = 0.60;            % m in [0.2, 0.8]
        params.V_ref    = params.V_bus * params.modIndex;
        params.Ra       = 1.0;             % [Ohm]
        params.La       = 0.5e-3;          % [H]   0.5 mH
        params.Ke       = 0.05;            % [V/(rad/s)]
        params.Ki       = 0.05;            % [N*m/A] (SI equality for ideal PMDC motor)
        params.J_motor  = 1e-4;            % [kg*m^2]
        params.J_extra  = 0;               % [kg*m^2]
        params.J_total  = 1e-4;            % [kg*m^2]
        params.B_visc   = 1e-5;            % [N*m*s/rad]
        params.i_noload = 0.05;            % [A]
        params.w_noload = 2292;            % [rpm]
        params.R_rotor  = 0.025;           % [m] Article Sec III: R = 0.025 m
        params.motorPreset = '';

    otherwise
        error('Unknown motorMode "%s". Use "maxon_re65_fig" or "article_text_12v".', motorMode);
end

%% 4. Flexible Shaft Parameters (Fig 9 - Simscape Driveline Flexible Shaft)
params.shaft_length     = 0.35;      % [m] Total shaft length
params.shaft_d_outer    = 0.020;     % [m] Outer diameter (20 mm)
params.shaft_d_inner    = 0.000;     % [m] Solid shaft
params.shaft_density    = 7800;      % [kg/m^3] Steel
params.shaft_E          = 200e9;     % [Pa] Young's modulus
params.shaft_G          = 79.3e9;    % [Pa] Shear modulus
params.shaft_stiffness  = 2e5;       % [N*m/rad] Torsional stiffness (if lumped mode)
params.shaft_inertia    = 5e-4;      % [kg*m^2]
params.shaft_damp_ratio = 0.10;      % Healthy damping ratio (Article Sec III)
params.shaft_n_segments = 4;
params.shaft_unbalance_MR = 1e-4;    % [kg*m] Baseline residual static unbalance

%% 5. Bearing & Friction Parameters (Fig 1 - Bearing + Constant 10 N load)
params.bearing_load_N   = 10;        % [N] Constant block labeled "10" in Fig 1
params.bearing_f_coeff  = 0.0015;    % Healthy rolling bearing friction coeff
params.bearing_fault_factor = 1.0;   % 1.0 = healthy; >1 = worn bearing
params.bearing_fn_Hz    = 120;       % [Hz] Article Sec III: resonance frequency f_n = 120 Hz
params.bearing_zeta     = 0.10;      % Healthy damping ratio zeta = 0.10
params.bearing_K_res    = 0.015;     % Coupling gain from PWM ripple to bearing housing

%% 6. Three-Axis Accelerometer & Gyroscope (Fig 6 - Aerospace Blockset)
params.CGxyz            = [0; 0; 0];        % [m] Accelerometer at shaft CG
params.Gxyz             = [0; 0; -9.81];    % [m/s^2] Gravity vector (Ameas = Ab - g -> Fig 7: +9.81 m/s^2)
params.acc_wn           = 190;              % [rad/s] Default Aerospace Blockset natural freq
params.acc_zeta         = 0.707;            % Default damping ratio
params.acc_noise_pow    = [1e-3 1e-3 1e-3]; % Default noise power (Fig 7)
params.acc_seeds        = [23093 23094 23095];

%% 7. Fault Scenario Injection (Article Sec III, VI, VII & Eq 1, Eq 2)
params.imbalance_Tfault = 0.0;       % [N*m] Sinusoidal fault torque amplitude at f_r
params.imbalance_MR     = 1e-4;      % [kg*m] Static unbalance mass*radius in Flexible Shaft
params.eq1_K            = 0.025;     % Gain K in Eq (1): A_v(f) = K*m*V_dc / |1-(f/f_n)^2 + j*2*zeta*f/f_n|
params.fault_start_time = 0.0;       % [s] Set >0 (e.g., 5.0) to inject fault mid-simulation

switch params.faultMode
    case 'healthy'
        params.imbalance_Tfault     = 0.0;
        params.imbalance_MR         = 1e-4;     % Tiny residual manufacturing unbalance
        params.bearing_zeta         = 0.10;     % Article: healthy zeta = 0.1
        params.shaft_damp_ratio     = 0.10;
        params.bearing_fault_factor = 1.0;

    case 'imbalance'
        params.imbalance_Tfault     = 0.02;     % Article Sec VI: 0.02 N*m sinusoidal torque
        params.imbalance_MR         = 5e-3;     % Amplified mass eccentricity for Flexible Shaft
        params.bearing_zeta         = 0.10;
        params.shaft_damp_ratio     = 0.10;
        params.bearing_fault_factor = 1.0;

    case 'bearing_wear'
        params.imbalance_Tfault     = 0.0;
        params.imbalance_MR         = 5e-4;
        params.bearing_zeta         = 0.02;     % Article Sec III & VI: zeta drops 0.1 -> 0.02
        params.shaft_damp_ratio     = 0.02;
        params.bearing_fault_factor = 4.5;      % Elevated bearing friction

    case 'both'
        params.imbalance_Tfault     = 0.02;
        params.imbalance_MR         = 5e-3;
        params.bearing_zeta         = 0.02;
        params.shaft_damp_ratio     = 0.02;
        params.bearing_fault_factor = 4.5;

    otherwise
        error('Unknown faultMode "%s". Use healthy, imbalance, bearing_wear, or both.', faultMode);
end

%% 8. Statistical Detection Threshold (Article Sec III: +/- 3*sigma)
params.sigma_mult = 3.0;             % False alarm < 0.3% under Gaussian assumption

%% 9. Export convenient base-workspace variables used directly by Simulink blocks
assignin('base', 'params', params);
assignin('base', 'CGxyz',  params.CGxyz);
assignin('base', 'Gxyz',   params.Gxyz);
assignin('base', 'V_ref',  params.V_ref);
assignin('base', 'F_pwm',  params.pwmFreq);
assignin('base', 'Load_N', params.bearing_load_N);
assignin('base', 'R_rotor', params.R_rotor);
assignin('base', 'T_fault_amp', params.imbalance_Tfault);
assignin('base', 'fn_bear', params.bearing_fn_Hz);
assignin('base', 'zeta_bear', params.bearing_zeta);

fprintf('[init_params] Loaded mode="%s" | fault="%s" | V_bus=%.1fV | V_ref=%.2fV | f_pwm=%dHz | zeta=%.2f | T_fault=%.3f N*m\n', ...
    params.motorMode, params.faultMode, params.V_bus, params.V_ref, params.pwmFreq, params.bearing_zeta, params.imbalance_Tfault);

end

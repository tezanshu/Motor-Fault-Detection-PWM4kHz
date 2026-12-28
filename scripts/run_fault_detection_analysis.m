%% run_fault_detection_analysis.m
% =========================================================================
%  One-Click End-to-End Runner & Fault Analysis Script
%  Replicates ALL scenarios & output plots from:
%    https://wiredwhite.com/motor-fault-detection-vibration-analysis/
%
%  What this script does:
%    1. Builds MotorFaultDetection_PWM4kHz.slx (if not already present)
%    2. Runs 3 scenarios:
%         (a) healthy
%         (b) imbalance     (T_fault = 0.02 N*m sinusoidal at f_r)
%         (c) bearing_wear  (f_n = 120 Hz, zeta reduced 0.10 -> 0.02)
%    3. Computes sliding-window means (mu_Wx, mu_Wy, mu_Wz, mu_dwx, mu_dwy, mu_dwz)
%       plus f_r, m, v = 2*pi*R*f_r and +/-3*sigma fault thresholds
%    4. Prints a clean Diagnostic Summary Table
%    5. Plots Figures matching the WiredWhite article (Eq 1, Velocity,
%       Acceleration, Current, Torque, 3-Axis Accelerometer, Healthy vs Faulty)
% =========================================================================

clear; clc; close all;

motorMode = 'maxon_re65_fig';   % Switch to 'article_text_12v' for the 12 V prose spec
modelName = 'MotorFaultDetection_PWM4kHz';

%% Step 0: Resolve Project Folders
scriptDir  = fileparts(mfilename('fullpath'));
projectDir = fullfile(scriptDir, '..');
modelsDir  = fullfile(projectDir, 'models');
figuresDir = fullfile(projectDir, 'results', 'figures');
addpath(scriptDir, modelsDir);
if ~exist(modelsDir, 'dir'),  mkdir(modelsDir);  end
if ~exist(figuresDir, 'dir'), mkdir(figuresDir); end

%% Step 1: Build Model (if missing)
modelPath = fullfile(modelsDir, [modelName '.slx']);
if ~exist(modelPath, 'file')
    build_motor_fault_model('healthy', motorMode, false);
end

%% Step 2: Run All 3 Scenarios
scenarios = {'healthy', 'imbalance', 'bearing_wear'};
results = struct();

for s = 1:numel(scenarios)
    mode = scenarios{s};
    fprintf('\n====================================================\n');
    fprintf(' Running scenario [%d/3]: %s\n', s, upper(mode));
    fprintf('====================================================\n');

    if bdIsLoaded(modelName)
        close_system(modelName, 0);
    end
    load_system(modelPath);
    % Call init_params AFTER load_system so model PreLoadFcn does not reset params to 'healthy'
    params = init_params(mode, motorMode);

    % Update key fault-dependent block parameters cleanly before simulation
    try
        set_param([modelName '/Inertia'], 'inertia', num2str(max(params.J_extra, 1e-6)));
        set_param([modelName '/Bearing'], 'f_coeff', num2str(params.bearing_f_coeff));
        set_param([modelName '/Shaft/Flexible Shaft'], 'damping_ratio', num2str(params.shaft_damp_ratio));
        set_param([modelName '/Shaft/Flexible Shaft'], 'offsetMR', sprintf('[%.6g, %.6g]', params.imbalance_MR, params.imbalance_MR));
    catch
    end

    % Update Fault Torque MATLAB Function parameters
    try
        sf = sfroot();
        ch = sf.find('-isa', 'Stateflow.EMChart', 'Path', [modelName '/Fault Torque Injector/FaultTorqueFcn']);
        if ~isempty(ch)
            ch.Script = sprintf([ ...
                'function T_fault = fcn(fr, t)\n', ...
                't0 = %.4f;\n', ...
                'if t < t0, T_fault = 0; return; end\n', ...
                'A_imb = %.6f; f_n = %.4f; zeta = %.4f;\n', ...
                'K_eq1 = %.6f; m = %.4f; Vdc = %.4f;\n', ...
                'T_imb = A_imb * sin(2*pi*max(abs(fr),0.1)*t);\n', ...
                'wear_active = double(zeta < 0.05);\n', ...
                'mag_res = (K_eq1 * m * Vdc) / sqrt((1 - 0.99^2)^2 + (2*zeta*0.99)^2);\n', ...
                'T_bear = wear_active * 0.015 * mag_res * sin(2*pi*f_n*t);\n', ...
                'T_fault = T_imb + T_bear;\n', ...
                'end\n'], ...
                params.fault_start_time, params.imbalance_Tfault, ...
                params.bearing_fn_Hz, params.bearing_zeta, ...
                params.eq1_K, params.modIndex, params.V_bus);
        end
        chBF = sf.find('-isa', 'Stateflow.EMChart', 'Path', [modelName '/Bearing friction/FrictionModel']);
        if ~isempty(chBF)
            chBF.Script = sprintf([ ...
                'function damp = fcn(t, fr)\n', ...
                'f_n = %.4f; zeta = %.4f; mu = %.6f; Load_N = %.4f;\n', ...
                'base_damp = mu * Load_N * (1 + 0.05*abs(fr));\n', ...
                'res_mod   = 1.0 / sqrt((1 - (fr/f_n)^2)^2 + (2*zeta*fr/f_n)^2);\n', ...
                'damp = base_damp * (1 + 0.02 * res_mod * sin(2*pi*f_n*t));\n', ...
                'end\n'], ...
                params.bearing_fn_Hz, params.bearing_zeta, ...
                params.bearing_f_coeff * params.bearing_fault_factor, params.bearing_load_N);
        end
    catch
    end

    simOut = sim(modelName, 'StopTime', num2str(params.stopTime), 'MaxStep', num2str(params.maxStep));
    results.(mode).params = params;
    results.(mode).simOut = simOut;

    % Compute steady-state statistical features (last 5 s)
    feat  = simOut.FaultFeaturesOut;
    tF    = feat.Time;
    idx   = tF >= max(tF(end) - 5.0, 0);
    dataF = feat.Data(idx, :);

    accTS  = simOut.ShaftAccelOut;
    aIdx   = accTS.Time >= max(accTS.Time(end) - 5.0, 0);
    dwz_ss = accTS.Data(aIdx);
    tA_ss  = accTS.Time(aIdx);

    velTS  = simOut.VelocityOut;
    vIdx   = velTS.Time >= max(velTS.Time(end) - 5.0, 0);
    rpm_ss = mean(velTS.Data(vIdx));
    fr_ss  = rpm_ss / 60;
    v_lin  = 2 * pi * params.R_rotor * fr_ss;

    dampTS = simOut.damp;
    dIdx   = dampTS.Time >= max(dampTS.Time(end) - 5.0, 0);
    damp_mean = mean(dampTS.Data(dIdx));

    % Uniformly resample dwz over last 5 s at 1000 Hz for clean FFT comparison
    tUni   = linspace(tA_ss(1), tA_ss(end), 5000)';
    dwzUni = interp1(tA_ss, dwz_ss, tUni, 'linear', 'extrap');
    dwzAC  = dwzUni - mean(dwzUni);
    Fs_u   = 1 / (tUni(2) - tUni(1));
    N_u    = numel(dwzAC);
    Y_u    = abs(fft(dwzAC)) / (N_u / 2);
    f_u    = (0:floor(N_u/2)-1) * (Fs_u / N_u);
    mag_u  = Y_u(1:floor(N_u/2));

    [~, iFr] = min(abs(f_u - fr_ss));
    [~, iFn] = min(abs(f_u - params.bearing_fn_Hz));

    results.(mode).mu        = mean(dataF, 1);
    results.(mode).sigma     = std(dataF, 0, 1);
    results.(mode).dataF     = dataF;
    results.(mode).tF_ss     = tF(idx);
    results.(mode).dwz_rms   = sqrt(mean(dwzAC.^2));
    results.(mode).dwz_pk    = max(abs(dwzAC));
    results.(mode).damp_mean = damp_mean;
    results.(mode).f_u       = f_u;
    results.(mode).mag_u     = mag_u;
    results.(mode).mag_fr    = mag_u(iFr);
    results.(mode).mag_fn    = mag_u(iFn);
    results.(mode).rpm       = rpm_ss;
    results.(mode).fr        = fr_ss;
    results.(mode).m         = params.modIndex;
    results.(mode).v         = v_lin;
end

%% Step 3: Print Diagnostic Comparison Table (+/- 3*sigma against Healthy)
mu_h      = results.healthy.mu;
sigma_h   = max(results.healthy.sigma, 1e-6);
dwz_rms_h = max(results.healthy.dwz_rms, 1e-6);

fprintf('\n\n================== FAULT DETECTION SUMMARY (+/- 3*sigma) ==================\n');
fprintf('%-14s | %7s | %5s | %6s | %9s | %9s | %9s | %9s | %9s | %s\n', ...
    'Scenario', 'f_r(Hz)', 'm', 'v(m/s)', 'mu_dwz', 'RMS_dwz', 'FFT@fr', 'FFT@120Hz', 'damp', 'Status');
fprintf('%s\n', repmat('-', 1, 114));

for s = 1:numel(scenarios)
    mode = scenarios{s};
    r = results.(mode);
    % Real-time +/- 3*sigma alarm: any window sample deviating > 3*sigma from healthy baseline
    winAlarmPct = 100 * mean(any(abs(r.dataF - mu_h) > 3 * sigma_h, 2));
    rmsAlarm    = r.dwz_rms > 3 * dwz_rms_h;
    statusStr   = 'HEALTHY';
    if winAlarmPct > 1.0 || rmsAlarm
        statusStr = sprintf('FAULT (%.1f%%)', winAlarmPct);
    end
    fprintf('%-14s | %7.2f | %5.2f | %6.2f | %9.4g | %9.4g | %9.4g | %9.4g | %9.4g | %s\n', ...
        mode, r.fr, r.m, r.v, r.mu(6), r.dwz_rms, r.mag_fr, r.mag_fn, r.damp_mean, statusStr);
end
fprintf('===========================================================================\n');

%% Step 4: Generate Plots Matching WiredWhite Article Figures
p = results.healthy.params;

% Figure A: Core Motor Signals (Healthy vs Faulty) -> Figs 2, 3, 4, 5
figure('Name', 'Motor Responses (Figs 2-5)', 'Color', 'w', 'Position', [80 80 1200 720]);
colors = {[0 0.45 0.74], [0.85 0.33 0.10], [0.47 0.67 0.19]};

subplot(2,2,1); hold on; grid on;
for s = 1:numel(scenarios)
    ts = results.(scenarios{s}).simOut.VelocityOut;
    plot(ts.Time, ts.Data, 'Color', colors{s}, 'LineWidth', 1.2, 'DisplayName', scenarios{s});
end
title('Fig 2: Angular Velocity of DC Motor'); xlabel('Time (s)'); ylabel('Velocity (RPM)'); legend('Location','southeast');

subplot(2,2,2); hold on; grid on;
for s = 1:numel(scenarios)
    ts = results.(scenarios{s}).simOut.ShaftAccelOut;
    plot(ts.Time, ts.Data, 'Color', colors{s}, 'LineWidth', 1.1, 'DisplayName', scenarios{s});
end
title('Fig 3: Angular Acceleration (d\omega/dt)'); xlabel('Time (s)'); ylabel('Acceleration (rad/s^2)'); legend;

subplot(2,2,3); hold on; grid on;
for s = 1:numel(scenarios)
    ts = results.(scenarios{s}).simOut.CurrentOut;
    plot(ts.Time, ts.Data, 'Color', colors{s}, 'LineWidth', 1.1, 'DisplayName', scenarios{s});
end
title('Fig 4: Armature Current'); xlabel('Time (s)'); ylabel('Current (A)'); legend;

subplot(2,2,4); hold on; grid on;
for s = 1:numel(scenarios)
    ts = results.(scenarios{s}).simOut.TorqueOut;
    plot(ts.Time, ts.Data, 'Color', colors{s}, 'LineWidth', 1.1, 'DisplayName', scenarios{s});
end
title('Fig 5: Electromagnetic Torque'); xlabel('Time (s)'); ylabel('Torque (N\cdotm)'); legend;

% Figure B: Three-Axis Accelerometer Output -> Fig 7
figure('Name', 'Three-Axis Accelerometer (Fig 7)', 'Color', 'w', 'Position', [120 120 1000 500]);
accH = results.healthy.simOut.AcceleroOut;
plot(accH.Time, accH.Data, 'LineWidth', 1.0); grid on;
title('Fig 7: Three-Axis Accelerometer Output (Healthy Baseline)');
xlabel('Time (s)'); ylabel('Acceleration (m/s^2)');
legend('Accelerometer:1 (X)', 'Accelerometer:2 (Y)', 'Accelerometer:3 (Z ~ 9.81 m/s^2)');

% Figure C: Equation (1) Analytical Resonance Curve (zeta = 0.10 vs zeta = 0.02)
figure('Name', 'Equation (1) Resonance Curve', 'Color', 'w', 'Position', [160 160 900 450]);
fVec = linspace(10, 300, 1000);
fn   = p.bearing_fn_Hz;
Av_h = (p.eq1_K * p.modIndex * p.V_bus) ./ abs(1 - (fVec/fn).^2 + 1j*(2*0.10*fVec/fn));
Av_w = (p.eq1_K * p.modIndex * p.V_bus) ./ abs(1 - (fVec/fn).^2 + 1j*(2*0.02*fVec/fn));
plot(fVec, Av_h, 'b-', 'LineWidth', 1.8, 'DisplayName', 'Healthy (\zeta = 0.10)'); hold on;
plot(fVec, Av_w, 'r--', 'LineWidth', 1.8, 'DisplayName', 'Bearing Wear (\zeta = 0.02)');
grid on;
title('Equation (1): PWM-Induced Vibration Amplitude A_v(f) around f_n = 120 Hz');
xlabel('Frequency f (Hz)'); ylabel('Vibration Amplitude A_v(f)');
legend('Location', 'northeast');
exportgraphics(gcf, fullfile(figuresDir, 'fig3_eq1_resonance_curve.png'), 'Resolution', 150);

% Figure D: Steady-State Fault Signatures (Time Zoom & FFT Spectrum)
figure('Name', 'Fault Signatures (Time & FFT)', 'Color', 'w', 'Position', [180 180 1150 480]);
subplot(1,2,1); hold on; grid on;
for s = 1:numel(scenarios)
    ts = results.(scenarios{s}).simOut.ShaftAccelOut;
    zIdx = ts.Time >= 14.8 & ts.Time <= 15.0;
    plot(ts.Time(zIdx), ts.Data(zIdx), 'Color', colors{s}, 'LineWidth', 1.1, 'DisplayName', scenarios{s});
end
title('Steady-State Angular Acceleration (14.8 - 15.0 s)');
xlabel('Time (s)'); ylabel('d\omega_z/dt (rad/s^2)'); legend('Location', 'best');

subplot(1,2,2); hold on; grid on;
for s = 1:numel(scenarios)
    r = results.(scenarios{s});
    plot(r.f_u, r.mag_u, 'Color', colors{s}, 'LineWidth', 1.2, 'DisplayName', scenarios{s});
end
xlim([0 200]);
title('FFT of Steady-State d\omega_z/dt (f_r \approx 29 Hz, f_n = 120 Hz)');
xlabel('Frequency (Hz)'); ylabel('Amplitude (rad/s^2)'); legend('Location', 'northeast');
exportgraphics(gcf, fullfile(figuresDir, 'fig4_fault_comparison_fft.png'), 'Resolution', 150);

% Save Figures A and B as well
figHandles = findall(0, 'Type', 'figure');
for k = 1:numel(figHandles)
    fName = get(figHandles(k), 'Name');
    if strcmp(fName, 'Motor Responses (Figs 2-5)')
        exportgraphics(figHandles(k), fullfile(figuresDir, 'fig1_motor_responses.png'), 'Resolution', 150);
    elseif strcmp(fName, 'Three-Axis Accelerometer (Fig 7)')
        exportgraphics(figHandles(k), fullfile(figuresDir, 'fig2_accelerometer_output.png'), 'Resolution', 150);
    end
end

if bdIsLoaded(modelName)
    close_system(modelName, 0);
end

fprintf('\n[DONE] All 3 scenarios simulated, figures plotted, and PNGs saved to %s\n', figuresDir);

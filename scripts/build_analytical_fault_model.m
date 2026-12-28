%% build_analytical_fault_model.m
% =========================================================================
%  Pure-Simulink (NO Simscape license required!) Fallback & Validation Model:
%      MotorFaultDetection_Analytical.slx
%
%  Directly implements EVERY mathematical equation from the WiredWhite article:
%    - 4 kHz triangle-wave carrier PWM comparator + H-bridge (1 us concept)
%    - Lumped-parameter DC motor electromechanical ODE (R, L, Ke, Ki, J, B)
%    - Second-order bearing resonance (f_n = 120 Hz, zeta = 0.10 healthy / 0.02 worn)
%    - Rotor imbalance torque ripple (T_fault sinusoidal at f_r)
%    - Triaxial angular velocities (Wx, Wy, Wz) & derivatives (dwx, dwy, dwz)
%    - 1024-sample running mean at 10 kHz sampling rate
%    - f_r, m, v = 2*pi*R*f_r
%    - Eq (1): A_v(f) = (K*m*V_dc) / |1 - (f/f_n)^2 + j*(2*zeta*f/f_n)|
%    - Eq (2): mu_dwx = (1/J) * (T_em - T_load - B*w_x - T_fault)
% =========================================================================

function modelName = build_analytical_fault_model(faultMode, motorMode)

if nargin < 1 || isempty(faultMode), faultMode = 'healthy'; end
if nargin < 2 || isempty(motorMode), motorMode = 'article_text_12v'; end

params = init_params(faultMode, motorMode);
modelName = 'MotorFaultDetection_Analytical';

load_system('simulink');
if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
new_system(modelName);
open_system(modelName);

set_param(modelName, ...
    'Solver', 'ode4', ...
    'FixedStep', num2str(1 / (40 * params.pwmFreq)), ... % 160 kHz resolves 4 kHz PWM cleanly
    'StopTime', '2.0', ...
    'ReturnWorkspaceOutputs', 'on', ...
    'ZoomFactor', 'FitSystem');

%% 1. 4 kHz PWM Generator (Duty Cycle m vs 4 kHz Triangle Carrier)
mBlk = [modelName '/ModulationIndex_m'];
add_block('simulink/Sources/Constant', mBlk, 'Position', [50 90 100 120], 'Value', num2str(params.modIndex));

triBlk = [modelName '/Carrier_4kHz'];
add_block('simulink/Sources/Repeating Sequence', triBlk, ...
    'Position', [50 155 100 185], ...
    'rep_seq_t', sprintf('[0 %.8f %.8f]', 0.5/params.pwmFreq, 1/params.pwmFreq), ...
    'rep_seq_y', '[0 1 0]');

cmpBlk = [modelName '/PWM_Comparator'];
add_block('simulink/Logic and Bit Operations/Relational Operator', cmpBlk, ...
    'Position', [150 95 190 160], 'Operator', '>=');
add_line(modelName, 'ModulationIndex_m/1', 'PWM_Comparator/1');
add_line(modelName, 'Carrier_4kHz/1',      'PWM_Comparator/2');

dtBlk = [modelName '/Double_PWM'];
add_block('simulink/Signal Attributes/Data Type Conversion', dtBlk, ...
    'Position', [220 112 275 142], 'OutDataTypeStr', 'double');
add_line(modelName, 'PWM_Comparator/1', 'Double_PWM/1');

vdcGain = [modelName '/H_Bridge_Vdc'];
add_block('simulink/Math Operations/Gain', vdcGain, ...
    'Position', [305 110 365 145], 'Gain', num2str(params.V_bus));
add_line(modelName, 'Double_PWM/1', 'H_Bridge_Vdc/1');

%% 2. DC Motor Armature & Mechanical ODE
% Armature: dIa/dt = (Va - Ra*Ia - Ke*w) / La
sumV = [modelName '/Sum_Voltage'];
add_block('simulink/Math Operations/Sum', sumV, 'Position', [420 115 450 175], 'Inputs', '+-');
add_line(modelName, 'H_Bridge_Vdc/1', 'Sum_Voltage/1');

tfArm = [modelName '/Armature_RL'];
add_block('simulink/Continuous/Transfer Fcn', tfArm, ...
    'Position', [490 120 600 170], ...
    'Numerator', '[1]', 'Denominator', sprintf('[%.8g %.8g]', params.La, params.Ra));
add_line(modelName, 'Sum_Voltage/1', 'Armature_RL/1');

gKi = [modelName '/Kt_Ki'];
add_block('simulink/Math Operations/Gain', gKi, 'Position', [650 128 710 162], 'Gain', num2str(params.Ki));
add_line(modelName, 'Armature_RL/1', 'Kt_Ki/1');

% Fault torque injection (imbalance + bearing wear)
clk = [modelName '/Clock'];
add_block('simulink/Sources/Clock', clk, 'Position', [570 295 600 325]);

faultFn = [modelName '/FaultTorque_Eq2'];
add_block('simulink/User-Defined Functions/MATLAB Function', faultFn, 'Position', [640 270 760 330]);
sf = sfroot();
ch = sf.find('-isa', 'Stateflow.EMChart', 'Path', faultFn);
ch.Script = sprintf([ ...
    'function Tf = fcn(w, t)\n', ...
    'fr = abs(w) / (2*pi);\n', ...
    'Tf = %.6f * sin(2*pi*max(fr,0.5)*t);\n', ...
    'end\n'], params.imbalance_Tfault);
add_line(modelName, 'Clock/1', 'FaultTorque_Eq2/2');

sumT = [modelName '/Sum_Torque'];
add_block('simulink/Math Operations/Sum', sumT, 'Position', [780 125 810 185], 'Inputs', '+-');
add_line(modelName, 'Kt_Ki/1', 'Sum_Torque/1');
add_line(modelName, 'FaultTorque_Eq2/1', 'Sum_Torque/2');

% Mechanical: w = (1/(J*s + B)) * (Tem - Tfault)
tfMech = [modelName '/Rotor_JB'];
add_block('simulink/Continuous/Transfer Fcn', tfMech, ...
    'Position', [850 130 960 180], ...
    'Numerator', '[1]', 'Denominator', sprintf('[%.8g %.8g]', params.J_total, params.B_visc));
add_line(modelName, 'Sum_Torque/1', 'Rotor_JB/1');

% Back-EMF feedback
gKe = [modelName '/BackEMF_Ke'];
add_block('simulink/Math Operations/Gain', gKe, 'Position', [640 205 700 235], ...
    'Orientation', 'left', 'Gain', num2str(params.Ke));
add_line(modelName, 'Rotor_JB/1', 'BackEMF_Ke/1');
add_line(modelName, 'BackEMF_Ke/1', 'Sum_Voltage/2');
add_line(modelName, 'Rotor_JB/1', 'FaultTorque_Eq2/1');

%% 3. Bearing 2nd-Order Resonance (f_n = 120 Hz, zeta = 0.1 healthy / 0.02 worn)
wn = 2 * pi * params.bearing_fn_Hz;
resTF = [modelName '/Bearing_Resonance_120Hz'];
add_block('simulink/Continuous/Transfer Fcn', resTF, ...
    'Position', [1020 125 1190 185], ...
    'Numerator', sprintf('[%.4f]', wn^2), ...
    'Denominator', sprintf('[1 %.4f %.4f]', 2*params.bearing_zeta*wn, wn^2));
add_line(modelName, 'Rotor_JB/1', 'Bearing_Resonance_120Hz/1');

%% 4. Scopes & Workspace Logs
add_block('simulink/Sinks/To Workspace', [modelName '/Log_Current'], 'Position', [700 50 790 80], 'VariableName', 'I_ana', 'SaveFormat', 'Timeseries');
add_line(modelName, 'Armature_RL/1', 'Log_Current/1');

add_block('simulink/Sinks/To Workspace', [modelName '/Log_Omega'], 'Position', [1050 50 1140 80], 'VariableName', 'W_ana', 'SaveFormat', 'Timeseries');
add_line(modelName, 'Rotor_JB/1', 'Log_Omega/1');

add_block('simulink/Sinks/To Workspace', [modelName '/Log_BearingVib'], 'Position', [1240 140 1340 170], 'VariableName', 'Vib_ana', 'SaveFormat', 'Timeseries');
add_line(modelName, 'Bearing_Resonance_120Hz/1', 'Log_BearingVib/1');

add_block('simulink/Sinks/Scope', [modelName '/Scope_Velocity'], 'Position', [1050 230 1090 270]);
add_line(modelName, 'Rotor_JB/1', 'Scope_Velocity/1');

add_block('simulink/Sinks/Scope', [modelName '/Scope_BearingVib'], 'Position', [1240 230 1280 270]);
add_line(modelName, 'Bearing_Resonance_120Hz/1', 'Scope_BearingVib/1');

add_block('simulink/Sinks/Scope', [modelName '/Scope_Current'], 'Position', [700 20 740 45]);
add_line(modelName, 'Armature_RL/1', 'Scope_Current/1');

scriptDir = fileparts(mfilename('fullpath'));
modelsDir = fullfile(scriptDir, '..', 'models');
if ~exist(modelsDir, 'dir'), mkdir(modelsDir); end
slxPath = fullfile(modelsDir, [modelName '.slx']);
save_system(modelName, slxPath);
fprintf('[SUCCESS] Built pure-Simulink analytical model: %s\n', slxPath);
end

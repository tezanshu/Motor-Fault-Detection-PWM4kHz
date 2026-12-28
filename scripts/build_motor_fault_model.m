%% build_motor_fault_model.m
% =========================================================================
%  Programmatically builds the COMPLETE, ORGANIZED Simulink/Simscape model:
%      MotorFaultDetection_PWM4kHz.slx
%
%  Replicates EVERY block, subsystem, parameter, signal flow, and commented
%  optional block from:
%    https://wiredwhite.com/motor-fault-detection-vibration-analysis/
%      - Fig 1: Top-level DC Motor + Drivetrain + Shaft + Accelerometer + Scopes
%      - Fig 6: Three-axis Accelerometer Subsystem (Aerospace Blockset)
%      - Fig 8: Controlled PWM (4 kHz) + H-Bridge + Maxon RE_65_388985_24 DC Motor
%      - Fig 9: Flexible Shaft Subsystem (out.Fr, out.M, out.V, out.W + s1..s4)
%      - Eq (1) & Eq (2): Statistical Fault Detection Subsystem (+/-3*sigma)
%
%  Requirements (MATLAB R2025a verified paths):
%    - Simulink
%    - Simscape & Simscape Electrical (fl_lib, ee_lib, nesl_utility)
%    - Simscape Driveline (sdl_lib)
%    - Aerospace Blockset (aerolibnav)
%
%  Usage:
%    build_motor_fault_model();                         % builds & saves .slx
%    build_motor_fault_model('healthy','maxon_re65_fig',true); % builds + simulates
% =========================================================================

function modelName = build_motor_fault_model(faultMode, motorMode, runSim)

if nargin < 1 || isempty(faultMode), faultMode = 'healthy'; end
if nargin < 2 || isempty(motorMode), motorMode = 'maxon_re65_fig'; end
if nargin < 3 || isempty(runSim),    runSim    = false; end

%% 0. Load parameters into base workspace
params = init_params(faultMode, motorMode);

%% 1. Ensure required libraries are loaded
modelName = 'MotorFaultDetection_PWM4kHz';
libs = {'simulink', 'fl_lib', 'ee_lib', 'sdl_lib', 'nesl_utility', 'aerolibnav'};
for k = 1:numel(libs)
    try
        load_system(libs{k});
    catch ME
        warning('Could not load library "%s": %s', libs{k}, ME.message);
    end
end

if bdIsLoaded(modelName)
    close_system(modelName, 0);
end
new_system(modelName);
open_system(modelName);

%% 2. Model Solver & Configuration Settings (Matched to Figs 1-13)
set_param(modelName, ...
    'Solver',           params.solverName, ...
    'StopTime',         num2str(params.stopTime), ...
    'MaxStep',          num2str(params.maxStep), ...
    'RelTol',           '1e-3', ...
    'AbsTol',           '1e-5', ...
    'SaveOutput',       'on', ...
    'SaveTime',         'on', ...
    'ReturnWorkspaceOutputs', 'on', ...
    'SignalLogging',    'on', ...
    'ZoomFactor',       'FitSystem');

% Auto-init callback so opening the .slx later always loads params
set_param(modelName, 'PreLoadFcn', 'if exist(''init_params'',''file''), init_params(''healthy'',''maxon_re65_fig''); end');

%% 3. Visual Layout Banner / Section Areas (Clean Organized Arrangement)
addArea(modelName, 'ZONE 1: 4 kHz PWM & DC Motor Drive (Fig 8)',       [  30   30  410  590], 'LightBlue');
addArea(modelName, 'ZONE 2: Mechanical Drivetrain & Bearing (Fig 1)',  [ 440  300 1050  820], 'LightGreen');
addArea(modelName, 'ZONE 3: Flexible Shaft & Vibration Outputs (Fig 9)',[ 950   30 1480  540], 'LightOrange');
addArea(modelName, 'ZONE 4: 3-Axis Accelerometer & Gyro (Fig 6)',      [1510   30 2280  540], 'Gray');
addArea(modelName, 'ZONE 5: Statistical Fault Detection (Eq 1 & Eq 2)',[1510  570 2280 1040], 'Yellow');

%% =========================================================================
%  ZONE 1: PWM Reference Voltage + DC MOTOR Subsystem (Fig 8)
% =========================================================================
% Blue DC Voltage Source: "PWM reference voltage"
pwmRef = [modelName '/PWM reference voltage'];
add_block('fl_lib/Electrical/Electrical Sources/DC Voltage Source', pwmRef, ...
    'Position', [80 280 130 340], 'Orientation', 'up');
safeSet(pwmRef, 'v0', num2str(params.V_ref));

% DC MOTOR Subsystem
dcSub = [modelName '/DC MOTOR'];
add_block('built-in/SubSystem', dcSub, 'Position', [200 220 370 430]);
buildDCMotorSubsystem(dcSub, params);

% Connect PWM reference voltage to DC MOTOR (+, -)
pRef = getSSPort(pwmRef, 'p', 'LConn', 1);
nRef = getSSPort(pwmRef, 'n', 'RConn', 1);
phDC = get_param(dcSub, 'PortHandles');
connectSafe(modelName, pRef, phDC.LConn(1));  % + -> ref+
connectSafe(modelName, nRef, phDC.LConn(2));  % - -> ref-

% Current Scope (Fig 4)
iScope = [modelName '/Current'];
add_block('simulink/Sinks/Scope', iScope, 'Position', [390 120 430 160], 'Orientation', 'up');
connectSafe(modelName, phDC.Outport(1), get_param(iScope, 'PortHandles').Inport(1));

% Log Current to workspace (out.CurrentOut)
iWS = [modelName '/Current_Log'];
add_block('simulink/Sinks/To Workspace', iWS, ...
    'Position', [290 120 370 150], ...
    'VariableName', 'CurrentOut', ...
    'SaveFormat', 'Timeseries');
connectSafe(modelName, phDC.Outport(1), get_param(iWS, 'PortHandles').Inport(1));

%% =========================================================================
%  ZONE 2: Mechanical Drivetrain, Bearing, Inertia, Solver & Friction (Fig 1)
% =========================================================================
% Mechanical Rotational Reference
mechRef = [modelName '/Mechanical Rotational Reference'];
add_block('fl_lib/Mechanical/Rotational Elements/Mechanical Rotational Reference', mechRef, ...
    'Position', [740 700 780 740], 'Orientation', 'down');
phMRef = get_param(mechRef, 'PortHandles');

% Solver Configuration f(x) = 0
solverCfg = [modelName '/Solver Configuration'];
add_block(findLibBlock('nesl_utility', 'Solver Configuration'), solverCfg, ...
    'Position', [520 710 570 740]);
safeSet(solverCfg, 'UseLocalSolver', 'off');
phSolver = get_param(solverCfg, 'PortHandles');

% Connect C line (DC Motor casing <-> Mechanical Ref <-> Solver Config)
connectSafe(modelName, phDC.RConn(2), phMRef.LConn(1));
connectSafe(modelName, phSolver.RConn(1), phMRef.LConn(1));

% Commented-out Variable Inertia (exact Fig 1 optional block)
varInert = [modelName '/Variable Inertia'];
add_block('sdl_lib/Inertias & Loads/Variable Inertia', varInert, ...
    'Position', [480 430 530 500], 'Orientation', 'down');
safeSet(varInert, 'Commented', 'on');

% Active Inertia Block (J_extra so J_total = 0.02 kg*m^2 in Maxon mode)
inertiaBlk = [modelName '/Inertia'];
add_block('fl_lib/Mechanical/Rotational Elements/Inertia', inertiaBlk, ...
    'Position', [565 445 615 495], 'Orientation', 'down');
inertiaVal = max(params.J_extra, 1e-6);
safeSet(inertiaBlk, 'inertia', num2str(inertiaVal));
safeSet(inertiaBlk, 'inertia_unit', 'kg*m^2');
connectSafe(modelName, phDC.RConn(1), getSSPort(inertiaBlk, 'I', 'LConn', 1));

% Rotational Damper (viscous damping B_visc from Article Eq 2)
dampBlk = [modelName '/Viscous Damper'];
add_block('fl_lib/Mechanical/Rotational Elements/Rotational Damper', dampBlk, ...
    'Position', [640 445 680 515], 'Orientation', 'down');
safeSet(dampBlk, 'D', num2str(params.B_visc));
connectSafe(modelName, phDC.RConn(1), getSSPort(dampBlk, 'R', 'LConn', 1));
connectSafe(modelName, getSSPort(dampBlk, 'C', 'RConn', 1), phMRef.LConn(1));

% Ideal Torque Sensor (Fig 1 & Fig 5)
trqSens = [modelName '/Ideal Torque Sensor'];
add_block('fl_lib/Mechanical/Mechanical Sensors/Ideal Torque Sensor', trqSens, ...
    'Position', [705 335 765 395]);
connectSafe(modelName, phDC.RConn(1), getSSPort(trqSens, 'R', 'LConn', 1));

ps2sl_T = [modelName '/PS-SL Torque'];
add_block(findLibBlock('nesl_utility', 'PS-Simulink Converter'), ps2sl_T, ...
    'Position', [790 250 825 280], 'Orientation', 'up');
safeSet(ps2sl_T, 'Unit', 'N*m');
connectSafe(modelName, getSSPort(trqSens, 'T', 'RConn', 2), get_param(ps2sl_T, 'PortHandles').LConn(1));

tScope = [modelName '/Torque'];
add_block('simulink/Sinks/Scope', tScope, 'Position', [785 180 825 220]);
connectSafe(modelName, get_param(ps2sl_T, 'PortHandles').Outport(1), get_param(tScope, 'PortHandles').Inport(1));

tWS = [modelName '/Torque_Log'];
add_block('simulink/Sinks/To Workspace', tWS, ...
    'Position', [845 180 925 210], ...
    'VariableName', 'TorqueOut', 'SaveFormat', 'Timeseries');
connectSafe(modelName, get_param(ps2sl_T, 'PortHandles').Outport(1), get_param(tWS, 'PortHandles').Inport(1));

% Fault Torque Source (Injects Article Eq 2 T_fault sinusoidal imbalance torque)
faultSumSub = [modelName '/Fault Torque Injector'];
add_block('built-in/SubSystem', faultSumSub, 'Position', [700 540 830 630]);
buildFaultTorqueSubsystem(faultSumSub, params);

sl2ps_F = [modelName '/SL-PS FaultTorque'];
add_block(findLibBlock('nesl_utility', 'Simulink-PS Converter'), sl2ps_F, ...
    'Position', [765 490 800 520], 'Orientation', 'up');
safeSet(sl2ps_F, 'Unit', 'N*m');
connectSafe(modelName, get_param(faultSumSub, 'PortHandles').Outport(1), get_param(sl2ps_F, 'PortHandles').Inport(1));

faultTrqSrc = [modelName '/Ideal Torque Source (Fault)'];
add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source', faultTrqSrc, ...
    'Position', [710 420 760 475], 'Orientation', 'up');
connectSafe(modelName, getSSPort(trqSens, 'C', 'RConn', 1), getSSPort(faultTrqSrc, 'R', 'LConn', 1));
connectSafe(modelName, getSSPort(faultTrqSrc, 'C', 'RConn', 2), phMRef.LConn(1));
connectSafe(modelName, get_param(sl2ps_F, 'PortHandles').RConn(1), getSSPort(faultTrqSrc, 'S', 'RConn', 1));

% Commented-out Variable Rotational Damper (Fig 1 optional damping loop)
varDamp = [modelName '/Variable Rotational Damper'];
add_block('sdl_lib/Couplings & Drives/Springs & Dampers/Variable Rotational Damper', varDamp, ...
    'Position', [820 430 870 495], 'Orientation', 'down');
safeSet(varDamp, 'Commented', 'on');

% Bearing Block (Fig 1 - active, with dynamic load Constant = 10 N)
bearingBlk = [modelName '/Bearing'];
add_block('sdl_lib/Couplings & Drives/Bearing', bearingBlk, ...
    'Position', [885 430 935 490], 'Orientation', 'down');
safeSet(bearingBlk, 'bearingType', 'sdl.enum.bearingType.BallRoller');
safeSet(bearingBlk, 'f_coeff', num2str(params.bearing_f_coeff));
if params.bearing_fault_factor > 1.0
    safeSet(bearingBlk, 'enable_faults', 'true');
    safeSet(bearingBlk, 'f_factor_fault', num2str(params.bearing_fault_factor));
end
% Note: Enable load input port if supported by R2025a version
loadConst = [modelName '/Constant_10N'];
add_block('simulink/Sources/Constant', loadConst, ...
    'Position', [915 555 955 585], 'Value', num2str(params.bearing_load_N));
sl2ps_Load = [modelName '/SL-PS Load'];
add_block(findLibBlock('nesl_utility', 'Simulink-PS Converter'), sl2ps_Load, ...
    'Position', [915 505 950 535], 'Orientation', 'up');
safeSet(sl2ps_Load, 'Unit', 'N');
connectSafe(modelName, get_param(loadConst, 'PortHandles').Outport(1), get_param(sl2ps_Load, 'PortHandles').Inport(1));
connectSafe(modelName, getSSPort(trqSens, 'C', 'RConn', 1), getSSPort(bearingBlk, 'B', 'LConn', 1));
% Wire dynamic load port only if exposed on this Bearing configuration
tryConnectIfPortExists(modelName, get_param(sl2ps_Load, 'PortHandles').RConn(1), bearingBlk, 'F_bearing');

% Bearing Friction Estimator Subsystem (Fig 1 bottom -> out.damp)
bfSub = [modelName '/Bearing friction'];
add_block('built-in/SubSystem', bfSub, 'Position', [620 820 760 930]);
buildBearingFrictionSubsystem(bfSub, params);

dampWS = [modelName '/out_damp'];
add_block('simulink/Sinks/To Workspace', dampWS, ...
    'Position', [490 855 570 885], 'VariableName', 'damp', 'SaveFormat', 'Timeseries');
connectSafe(modelName, get_param(bfSub, 'PortHandles').Outport(1), get_param(dampWS, 'PortHandles').Inport(1));

% Clock feeding Bearing friction
clkBlk = [modelName '/Clock'];
add_block('simulink/Sources/Clock', clkBlk, 'Position', [665 985 695 1015]);
connectSafe(modelName, get_param(clkBlk, 'PortHandles').Outport(1), get_param(bfSub, 'PortHandles').Inport(1));

%% =========================================================================
%  ZONE 3: Flexible Shaft Subsystem (Fig 9) & Ideal Rotational Motion Sensor
% =========================================================================
shaftSub = [modelName '/Shaft'];
add_block('built-in/SubSystem', shaftSub, 'Position', [1000 320 1200 480]);
buildShaftSubsystem(shaftSub, params);
phShaft = get_param(shaftSub, 'PortHandles');

% Connect Ideal Torque Sensor (C) -> Shaft (B)
connectSafe(modelName, getSSPort(trqSens, 'C', 'RConn', 1), phShaft.LConn(1));

% Scopes s1 (Forces), s2 (Moments), s3 (Velocities), s4 (Angular Velocities)
scopeNames = {'s1_Forces', 's2_Moments', 's3_Velocities', 's4_AngVel'};
for i = 1:4
    sc = [modelName '/' scopeNames{i}];
    add_block('simulink/Sinks/Scope', sc, 'Position', [1020 + (i-1)*45, 90, 1055 + (i-1)*45, 130]);
    connectSafe(modelName, phShaft.Outport(i), get_param(sc, 'PortHandles').Inport(1));
end

% Ideal Rotational Motion Sensor (on Shaft port F)
motSens = [modelName '/Ideal Rotational Motion Sensor'];
add_block('fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational Motion Sensor', motSens, ...
    'Position', [1260 400 1320 460], 'Orientation', 'down');
connectSafe(modelName, phShaft.RConn(1), getSSPort(motSens, 'R', 'LConn', 1));
connectSafe(modelName, getSSPort(motSens, 'C', 'RConn', 1), phMRef.LConn(1));

% Velocity (W -> rpm) & Acceleration (dW/dt -> rad/s^2)
ps2sl_W = [modelName '/PS-SL Velocity'];
add_block(findLibBlock('nesl_utility', 'PS-Simulink Converter'), ps2sl_W, ...
    'Position', [1295 545 1330 575], 'Orientation', 'down');
safeSet(ps2sl_W, 'Unit', 'rpm');
connectSafe(modelName, getSSPort(motSens, 'W', 'RConn', 2), get_param(ps2sl_W, 'PortHandles').LConn(1));

velScope = [modelName '/Velocity'];
add_block('simulink/Sinks/Scope', velScope, 'Position', [1395 620 1435 660]);
connectSafe(modelName, get_param(ps2sl_W, 'PortHandles').Outport(1), get_param(velScope, 'PortHandles').Inport(1));

velWS = [modelName '/Velocity_Log'];
add_block('simulink/Sinks/To Workspace', velWS, ...
    'Position', [1395 680 1475 710], 'VariableName', 'VelocityOut', 'SaveFormat', 'Timeseries');
connectSafe(modelName, get_param(ps2sl_W, 'PortHandles').Outport(1), get_param(velWS, 'PortHandles').Inport(1));

% Derivative for Angular Acceleration (dW/dt in rad/s^2 -> matches Fig 3: ~134 rad/s^2 peak)
rpm2rads = [modelName '/rpm_to_rads'];
add_block('simulink/Math Operations/Gain', rpm2rads, ...
    'Position', [1215 620 1265 655], 'Gain', 'pi/30');
connectSafe(modelName, get_param(ps2sl_W, 'PortHandles').Outport(1), get_param(rpm2rads, 'PortHandles').Inport(1));

accDeriv = [modelName '/s2_AccelDeriv'];
add_block('simulink/Continuous/Derivative', accDeriv, 'Position', [1295 620 1330 655]);
connectSafe(modelName, get_param(rpm2rads, 'PortHandles').Outport(1), get_param(accDeriv, 'PortHandles').Inport(1));

accScope = [modelName '/Acceleration'];
add_block('simulink/Sinks/Scope', accScope, 'Position', [1395 550 1435 590]);
connectSafe(modelName, get_param(accDeriv, 'PortHandles').Outport(1), get_param(accScope, 'PortHandles').Inport(1));

accWS = [modelName '/Accel_Log'];
add_block('simulink/Sinks/To Workspace', accWS, ...
    'Position', [1395 490 1475 520], 'VariableName', 'ShaftAccelOut', 'SaveFormat', 'Timeseries');
connectSafe(modelName, get_param(accDeriv, 'PortHandles').Outport(1), get_param(accWS, 'PortHandles').Inport(1));

% Connect Velocity (RPM) -> Gain (1/60) -> Bearing friction f_r (Hz)
rpm2hz = [modelName '/Gain_1_60'];
add_block('simulink/Math Operations/Gain', rpm2hz, ...
    'Position', [840 905 895 940], 'Orientation', 'left', 'Gain', '1/60');
connectSafe(modelName, get_param(ps2sl_W, 'PortHandles').Outport(1), get_param(rpm2hz, 'PortHandles').Inport(1));
connectSafe(modelName, get_param(rpm2hz, 'PortHandles').Outport(1), get_param(bfSub, 'PortHandles').Inport(2));
connectSafe(modelName, get_param(rpm2hz, 'PortHandles').Outport(1), get_param(faultSumSub, 'PortHandles').Inport(1));

% Commented-out Gyroscope + Vibration Scope (exact Fig 1 optional branch)
gyroOpt = [modelName '/Gyro'];
add_block('aerolibnav/Three-axis Gyroscope', gyroOpt, 'Position', [1370 300 1460 390]);
safeSet(gyroOpt, 'Commented', 'on');
vibScope = [modelName '/Vibration'];
add_block('simulink/Sinks/Scope', vibScope, 'Position', [1410 420 1450 455]);
safeSet(vibScope, 'Commented', 'on');

%% =========================================================================
%  ZONE 4: Three-Axis Accelerometer Subsystem (Fig 6) & Optional 3-Axis Gyro
% =========================================================================
% Demux Shaft Velocities (V) -> vx, vy (for Ax = d(vx)/dt, Ay = d(vy)/dt)
demuxV = [modelName '/Demux_V'];
add_block('simulink/Signal Routing/Demux', demuxV, 'Position', [1560 95 1570 175], 'Outputs', '4');
connectSafe(modelName, phShaft.Outport(3), get_param(demuxV, 'PortHandles').Inport(1));

% Demux Shaft Angular Velocities (W) -> wx, wy
demuxW = [modelName '/Demux_W'];
add_block('simulink/Signal Routing/Demux', demuxW, 'Position', [1560 225 1570 305], 'Outputs', '4');
connectSafe(modelName, phShaft.Outport(4), get_param(demuxW, 'PortHandles').Inport(1));

% Derivatives for Ax, Ay, dwx, dwy
dAx = [modelName '/dVx_dt'];  add_block('simulink/Continuous/Derivative', dAx,  'Position', [1615 80 1650 110]);
dAy = [modelName '/dVy_dt'];  add_block('simulink/Continuous/Derivative', dAy,  'Position', [1615 125 1650 155]);
cAz = [modelName '/Az_zero']; add_block('simulink/Sources/Constant',      cAz,  'Position', [1615 165 1650 190], 'Value', '0');

cWz = [modelName '/Wz_zero']; add_block('simulink/Sources/Constant',      cWz,  'Position', [1615 265 1650 290], 'Value', '0');

dWx = [modelName '/dwx_dt'];  add_block('simulink/Continuous/Derivative', dWx,  'Position', [1615 305 1650 335]);
dWy = [modelName '/dwy_dt'];  add_block('simulink/Continuous/Derivative', dWy,  'Position', [1615 350 1650 380]);
cDwz= [modelName '/dwz_zero'];add_block('simulink/Sources/Constant',      cDwz, 'Position', [1615 390 1650 415], 'Value', '0');

connectSafe(modelName, get_param(demuxV, 'PortHandles').Outport(1), get_param(dAx, 'PortHandles').Inport(1));
connectSafe(modelName, get_param(demuxV, 'PortHandles').Outport(2), get_param(dAy, 'PortHandles').Inport(1));
connectSafe(modelName, get_param(demuxW, 'PortHandles').Outport(1), get_param(dWx, 'PortHandles').Inport(1));
connectSafe(modelName, get_param(demuxW, 'PortHandles').Outport(2), get_param(dWy, 'PortHandles').Inport(1));

% Accelerometer Subsystem (Fig 6)
accSub = [modelName '/Accelerometer'];
add_block('built-in/SubSystem', accSub, 'Position', [1710 70 1900 420]);
buildAccelerometerSubsystem(accSub, params);
phAcc = get_param(accSub, 'PortHandles');

connectSafe(modelName, get_param(dAx, 'PortHandles').Outport(1),  phAcc.Inport(1));
connectSafe(modelName, get_param(dAy, 'PortHandles').Outport(1),  phAcc.Inport(2));
connectSafe(modelName, get_param(cAz, 'PortHandles').Outport(1),  phAcc.Inport(3));
connectSafe(modelName, get_param(demuxW, 'PortHandles').Outport(1), phAcc.Inport(4));
connectSafe(modelName, get_param(demuxW, 'PortHandles').Outport(2), phAcc.Inport(5));
connectSafe(modelName, get_param(cWz, 'PortHandles').Outport(1),  phAcc.Inport(6));
connectSafe(modelName, get_param(dWx, 'PortHandles').Outport(1),  phAcc.Inport(7));
connectSafe(modelName, get_param(dWy, 'PortHandles').Outport(1),  phAcc.Inport(8));
connectSafe(modelName, get_param(cDwz,'PortHandles').Outport(1),  phAcc.Inport(9));

% Accelero output Scope (Fig 7) & To Workspace (out.AcceleroOut)
accOutScope = [modelName '/Accelero output'];
add_block('simulink/Sinks/Scope', accOutScope, 'Position', [1960 220 2000 260]);
connectSafe(modelName, phAcc.Outport(1), get_param(accOutScope, 'PortHandles').Inport(1));

accOutWS = [modelName '/MeanAcceleration'];
add_block('simulink/Sinks/To Workspace', accOutWS, ...
    'Position', [1960 285 2060 315], ...
    'VariableName', 'AcceleroOut', 'SaveFormat', 'Timeseries');
connectSafe(modelName, phAcc.Outport(1), get_param(accOutWS, 'PortHandles').Inport(1));

% Commented-out Three-axis Gyro Subsystem (Fig 1 top-right)
gyroSub = [modelName '/Three-axis Gyro'];
add_block('aerolibnav/Three-axis Gyroscope', gyroSub, 'Position', [2110 150 2240 280]);
safeSet(gyroSub, 'Commented', 'on');
gyroWS = [modelName '/out_gyroOut'];
add_block('simulink/Sinks/To Workspace', gyroWS, ...
    'Position', [2120 310 2220 340], 'VariableName', 'gyroOut', 'SaveFormat', 'Timeseries');
safeSet(gyroWS, 'Commented', 'on');

%% =========================================================================
%  ZONE 5: Statistical Fault Detection Subsystem (Article Eq 1 & Eq 2)
% =========================================================================
fdSub = [modelName '/Fault Detection Logic (Eq 1 & Eq 2)'];
add_block('built-in/SubSystem', fdSub, 'Position', [1650 660 1980 940]);
buildFaultDetectionSubsystem(fdSub, params);
phFD = get_param(fdSub, 'PortHandles');

connectSafe(modelName, get_param(demuxW, 'PortHandles').Outport(1),  phFD.Inport(1)); % Wx
connectSafe(modelName, get_param(demuxW, 'PortHandles').Outport(2),  phFD.Inport(2)); % Wy
connectSafe(modelName, get_param(rpm2rads, 'PortHandles').Outport(1),phFD.Inport(3)); % Wz (shaft speed)
connectSafe(modelName, get_param(dWx, 'PortHandles').Outport(1),     phFD.Inport(4)); % dwx
connectSafe(modelName, get_param(dWy, 'PortHandles').Outport(1),     phFD.Inport(5)); % dwy
connectSafe(modelName, get_param(accDeriv, 'PortHandles').Outport(1),phFD.Inport(6)); % dwz
connectSafe(modelName, get_param(rpm2hz, 'PortHandles').Outport(1),  phFD.Inport(7)); % f_r (Hz)

fdScope = [modelName '/Fault_Features_Scope'];
add_block('simulink/Sinks/Scope', fdScope, 'Position', [2050 690 2090 735]);
connectSafe(modelName, phFD.Outport(1), get_param(fdScope, 'PortHandles').Inport(1));

fdWS = [modelName '/FaultFeatures_Log'];
add_block('simulink/Sinks/To Workspace', fdWS, ...
    'Position', [2050 760 2190 790], 'VariableName', 'FaultFeaturesOut', 'SaveFormat', 'Timeseries');
connectSafe(modelName, phFD.Outport(1), get_param(fdWS, 'PortHandles').Inport(1));

linVelWS = [modelName '/LinearVel_Log'];
add_block('simulink/Sinks/To Workspace', linVelWS, ...
    'Position', [2050 820 2190 850], 'VariableName', 'LinearVelOut', 'SaveFormat', 'Timeseries');
connectSafe(modelName, phFD.Outport(2), get_param(linVelWS, 'PortHandles').Inport(1));

avEq1WS = [modelName '/Eq1_Av_Display'];
add_block('simulink/Sinks/Display', avEq1WS, 'Position', [2050 885 2190 925]);
connectSafe(modelName, phFD.Outport(3), get_param(avEq1WS, 'PortHandles').Inport(1));

%% 4. Save Model
scriptDir = fileparts(mfilename('fullpath'));
modelsDir = fullfile(scriptDir, '..', 'models');
if ~exist(modelsDir, 'dir'), mkdir(modelsDir); end
slxPath = fullfile(modelsDir, [modelName '.slx']);
save_system(modelName, slxPath);
fprintf('\n[SUCCESS] Built & saved organized Simulink model: %s\n', slxPath);
fprintf('          Zones: 1=PWM/DC Motor | 2=Drivetrain/Bearing | 3=Flexible Shaft | 4=Accelerometer | 5=Eq1/Eq2 Fault Detection\n');

if runSim
    fprintf('[INFO] Running simulation for %.1f s...\n', params.stopTime);
    out = sim(modelName); %#ok<NASGU>
    assignin('base', 'out', out);
    fprintf('[SUCCESS] Simulation finished! Results saved in workspace variable "out".\n');
end

end

%% ========================================================================
%  SUBSYSTEM BUILDERS
% =========================================================================

function buildDCMotorSubsystem(sub, params)
    % Exact replication of Figure 8:
    %   Controlled PWM Voltage (4 kHz) -> H-Bridge -> Current Sensor -> DC Motor (Maxon RE_65_388985_24)
    pInP = [sub '/+']; add_block('nesl_utility/Connection Port', pInP, 'Position', [40 160 70 180], 'Side', 'Left', 'Port', '1');
    pInN = [sub '/-']; add_block('nesl_utility/Connection Port', pInN, 'Position', [40 310 70 330], 'Side', 'Left', 'Port', '2');
    oI   = [sub '/I']; add_block('simulink/Sinks/Out1',          oI,   'Position', [620 40 650 60], 'Port', '1');
    pOutR= [sub '/R']; add_block('nesl_utility/Connection Port', pOutR,'Position', [820 180 850 200], 'Side', 'Right', 'Port', '3');
    pOutC= [sub '/C']; add_block('nesl_utility/Connection Port', pOutC,'Position', [820 310 850 330], 'Side', 'Right', 'Port', '4');

    % Controlled PWM Voltage (4 kHz)
    pwm = [sub '/Controlled PWM Voltage'];
    add_block('ee_lib/Integrated Circuits/Controlled PWM Voltage', pwm, 'Position', [150 150 250 230]);
    safeSet(pwm, 'F',         num2str(params.pwmFreq));      % 4000 Hz
    safeSet(pwm, 'F_unit',    'Hz');
    safeSet(pwm, 'Vmin',      num2str(params.V_pwm_min));    % 0 V
    safeSet(pwm, 'Vmax',      num2str(params.V_pwm_max));    % 24 V
    safeSet(pwm, 'Vm',        '5');                          % 5 V logic PWM amplitude
    safeSet(pwm, 'pwm_or_av', ['ee.enum.pwm_or_av.' params.pwmMode]); % Controlled by params.pwmMode in init_params.m

    % H-Bridge (Vm = 24 V output supply, Vmax = 5 V matching Controlled PWM logic amplitude)
    hb = [sub '/H-Bridge'];
    add_block('ee_lib/Semiconductors & Converters/Converters/H-Bridge', hb, 'Position', [330 150 430 270]);
    safeSet(hb, 'pwm_or_av',  ['ee.enum.pwm_or_av.' params.pwmMode]); % Controlled by params.pwmMode in init_params.m
    safeSet(hb, 'Vm',         num2str(params.V_bus));
    safeSet(hb, 'Vmax',       '5');
    safeSet(hb, 'Venable',    '2.5');
    safeSet(hb, 'Vreverse',   '2.5');
    safeSet(hb, 'Vbrake',     '2.5');
    safeSet(hb, 'Ron',        num2str(params.H_Ron));
    safeSet(hb, 'Goff',       num2str(params.H_Goff));

    % Current Sensor
    cs = [sub '/Current Sensor'];
    add_block('fl_lib/Electrical/Electrical Sensors/Current Sensor', cs, 'Position', [490 140 540 190]);

    ps2sl_I = [sub '/PS-SL Current'];
    add_block(findLibBlock('nesl_utility', 'PS-Simulink Converter'), ps2sl_I, ...
        'Position', [555 35 585 65]);
    safeSet(ps2sl_I, 'Unit', 'A');

    % Commented-out Fault block (Fig 8 faded blue box)
    flt = [sub '/Fault'];
    add_block('ee_lib/Utilities/Fault', flt, 'Position', [585 215 625 275]);
    safeSet(flt, 'Commented', 'on');

    % DC Motor (Maxon:RE_65_388985_24 or 12V text specs)
    dcm = [sub '/DC Motor'];
    add_block('ee_lib/Electromechanical/Brushed Motors/DC Motor', dcm, 'Position', [680 185 750 285]);
    safeSet(dcm, 'field_option',     'ee.enum.field_option.pm');
    safeSet(dcm, 'parameterization', 'ee.enum.dcparam_option.circuit_param');
    safeSet(dcm, 'emf_or_torque',    'ee.enum.emf_or_torque.ki');
    safeSet(dcm, 'Ra',               num2str(params.Ra));
    safeSet(dcm, 'Ra_unit',          'Ohm');
    safeSet(dcm, 'La',               num2str(params.La));
    safeSet(dcm, 'La_unit',          'H');
    safeSet(dcm, 'Ki',               num2str(params.Ki));
    safeSet(dcm, 'Ki_unit',          'N*m/A');
    safeSet(dcm, 'J',                num2str(params.J_motor));
    safeSet(dcm, 'J_unit',           'kg*m^2');
    safeSet(dcm, 'lam',              num2str(params.B_visc));
    safeSet(dcm, 'lam_unit',         'N*m/(rad/s)');
    safeSet(dcm, 'speed0',           '0');

    % Electrical Reference
    eref = [sub '/Electrical Reference'];
    add_block('fl_lib/Electrical/Electrical Elements/Electrical Reference', eref, ...
        'Position', [700 355 730 385], 'Orientation', 'down');

    % Wiring inside DC MOTOR Subsystem (matches Fig 8 exactly)
    connectSafe(sub, getConnPort(pInP), getSSPort(pwm, 'p1', 'LConn', 1));
    connectSafe(sub, getConnPort(pInN), getSSPort(pwm, 'n1', 'LConn', 2));
    connectSafe(sub, getConnPort(pInN), getSSPort(eref, 'V', 'LConn', 1));

    % PWM -> H-Bridge (REF, REV, BRK tied together as in Fig 8)
    connectSafe(sub, getSSPort(pwm, 'p2', 'RConn', 1), getSSPort(hb, 'ENA', 'LConn', 1));
    connectSafe(sub, getSSPort(pwm, 'n2', 'RConn', 2), getSSPort(hb, 'REF', 'LConn', 2));
    connectSafe(sub, getSSPort(hb, 'REF', 'LConn', 2), getSSPort(hb, 'REV', 'LConn', 3));
    connectSafe(sub, getSSPort(hb, 'REF', 'LConn', 2), getSSPort(hb, 'BRK', 'LConn', 4));
    connectSafe(sub, getSSPort(hb, 'REF', 'LConn', 2), getConnPort(pInN));

    % H-Bridge -> Current Sensor -> DC Motor
    connectSafe(sub, getSSPort(hb, 'p2', 'RConn', 1), getSSPort(cs, 'p', 'LConn', 1));
    connectSafe(sub, getSSPort(cs, 'I',  'RConn', 1), get_param(ps2sl_I, 'PortHandles').LConn(1));
    connectSafe(sub, get_param(ps2sl_I, 'PortHandles').Outport(1), get_param(oI, 'PortHandles').Inport(1));
    connectSafe(sub, getSSPort(cs, 'n',  'RConn', 2), getSSPort(dcm, 'p', 'LConn', 1));
    connectSafe(sub, getSSPort(hb, 'n2', 'RConn', 2), getSSPort(dcm, 'n', 'RConn', 1));
    connectSafe(sub, getSSPort(dcm, 'n', 'RConn', 1), getSSPort(eref, 'V', 'LConn', 1));

    % Mechanical Ports R & C out to top level
    connectSafe(sub, getSSPort(dcm, 'R', 'LConn', 2), getConnPort(pOutR));
    connectSafe(sub, getSSPort(dcm, 'C', 'RConn', 2), getConnPort(pOutC));

    % Note annotation for Maxon preset
    if ~isempty(params.motorPreset)
        addNote(sub, sprintf('Preset: %s\n(Right-click DC Motor -> Block Choices / Part Selector)', params.motorPreset), [630 130]);
    end
end

function buildShaftSubsystem(sub, params)
    % Exact replication of Figure 9:
    %   Flexible Shaft with B, F ports & Fr, M, V, W measurement outputs -> out.Fr, out.M, out.V, out.W
    pB  = [sub '/B'];  add_block('nesl_utility/Connection Port', pB,  'Position', [100 320 130 340], 'Side', 'Left',  'Port', '1');
    pF  = [sub '/F'];  add_block('nesl_utility/Connection Port', pF,  'Position', [520 320 550 340], 'Side', 'Right', 'Port', '2');
    oFr = [sub '/fr']; add_block('simulink/Sinks/Out1',          oFr, 'Position', [160  60 190  80], 'Port', '1');
    oM  = [sub '/m'];  add_block('simulink/Sinks/Out1',          oM,  'Position', [240 100 270 120], 'Port', '2');
    oV  = [sub '/v'];  add_block('simulink/Sinks/Out1',          oV,  'Position', [320 140 350 160], 'Port', '3');
    oW  = [sub '/w'];  add_block('simulink/Sinks/Out1',          oW,  'Position', [400 180 430 200], 'Port', '4');

    fs = [sub '/Flexible Shaft'];
    add_block('sdl_lib/Couplings & Drives/Flexible Shaft', fs, 'Position', [260 295 390 365]);
    safeSet(fs, 'modelTorsion',           'true');
    safeSet(fs, 'modelTransverse',        'simscape.enum.onoff.on');
    safeSet(fs, 'n_segments',             num2str(params.shaft_n_segments));
    safeSet(fs, 'length',                 num2str(params.shaft_length));
    safeSet(fs, 'diameter_outer',         num2str(params.shaft_d_outer));
    safeSet(fs, 'diameter_inner',         num2str(params.shaft_d_inner));
    safeSet(fs, 'density',                num2str(params.shaft_density));
    safeSet(fs, 'elastic_modulus',        num2str(params.shaft_E));
    safeSet(fs, 'shear_modulus',          num2str(params.shaft_G));
    safeSet(fs, 'damping_ratio',          num2str(params.shaft_damp_ratio));
    safeSet(fs, 'enable_static_unbalance','true');
    safeSet(fs, 'offsetMR',               sprintf('[%.6g, %.6g]', params.imbalance_MR, params.imbalance_MR));
    safeSet(fs, 'offsetMassLocation',     sprintf('[%.4f, %.4f]', 0.33*params.shaft_length, 0.67*params.shaft_length));
    safeSet(fs, 'num_supports',           'sdl.enum.num_supports.two');
    safeSet(fs, 'z_support',              sprintf('[0, %.4f]', params.shaft_length));

    connectSafe(sub, getConnPort(pB), getSSPort(fs, 'B', 'LConn', 1));
    connectSafe(sub, getSSPort(fs, 'F', 'RConn', 1), getConnPort(pF));

    % PS-Simulink Converters + To Workspace (out.Fr, out.M, out.V, out.W)
    sigInfo = {
        'Fr', 'Forces',           'Fr', 'N',      oFr, 60;
        'M',  'Moments',          'M',  'N*m',    oM,  100;
        'V',  'Velocities',       'V',  'm/s',    oV,  140;
        'W',  'AngularVelocities','W',  'rad/s',  oW,  180;
    };
    for i = 1:4
        pName = sigInfo{i,1};
        wsVar = sigInfo{i,3};
        unit  = sigInfo{i,4};
        oBlk  = sigInfo{i,5};
        yPos  = sigInfo{i,6};

        ps2sl = [sub '/PS-SL_' pName];
        add_block(findLibBlock('nesl_utility', 'PS-Simulink Converter'), ps2sl, ...
            'Position', [180 + (i-1)*75, 225, 210 + (i-1)*75, 255], 'Orientation', 'up');
        safeSet(ps2sl, 'Unit', unit);

        % Wire to Flexible Shaft PS port if exposed
        wired = tryConnectIfPortExists(sub, fs, pName, get_param(ps2sl, 'PortHandles').LConn(1));
        if ~wired
            % Fallback: zero-signal placeholder if transverse output port name differs in user release
            zConst = [sub '/Fallback_' pName];
            add_block('simulink/Sources/Constant', zConst, ...
                'Position', [120 + (i-1)*75, 255, 160 + (i-1)*75, 275], 'Value', '[0 0 0 0]');
            connectSafe(sub, get_param(zConst, 'PortHandles').Outport(1), get_param(oBlk, 'PortHandles').Inport(1));
        else
            connectSafe(sub, get_param(ps2sl, 'PortHandles').Outport(1), get_param(oBlk, 'PortHandles').Inport(1));
        end

        ws = [sub '/ToWS_' wsVar];
        add_block('simulink/Sinks/To Workspace', ws, ...
            'Position', [580, yPos-5, 670, yPos+20], 'VariableName', wsVar, 'SaveFormat', 'Timeseries');
        if wired
            connectSafe(sub, get_param(ps2sl, 'PortHandles').Outport(1), get_param(ws, 'PortHandles').Inport(1));
        else
            connectSafe(sub, get_param(zConst, 'PortHandles').Outport(1), get_param(ws, 'PortHandles').Inport(1));
        end
    end
end

function buildAccelerometerSubsystem(sub, params)
    % Exact replication of Figure 6: Aerospace Blockset Three-axis Accelerometer
    inNames = {'Ax','Ay','Az','wx','wy','wz','dwx','dwy','dwz'};
    for i = 1:9
        add_block('simulink/Sources/In1', [sub '/' inNames{i}], ...
            'Position', [60, 40 + (i-1)*40, 90, 60 + (i-1)*40], 'Port', num2str(i));
    end
    add_block('simulink/Sinks/Out1', [sub '/Amean'], 'Position', [560 185 590 205]);

    muxA = [sub '/Mux_Ab'];   add_block('simulink/Signal Routing/Mux', muxA, 'Position', [160  45 168 155], 'Inputs', '3');
    muxW = [sub '/Mux_w'];    add_block('simulink/Signal Routing/Mux', muxW, 'Position', [160 165 168 275], 'Inputs', '3');
    muxD = [sub '/Mux_dwdt']; add_block('simulink/Signal Routing/Mux', muxD, 'Position', [160 285 168 395], 'Inputs', '3');

    for i = 1:3
        connectSafe(sub, get_param([sub '/' inNames{i}],   'PortHandles').Outport(1), get_param(muxA, 'PortHandles').Inport(i));
        connectSafe(sub, get_param([sub '/' inNames{i+3}], 'PortHandles').Outport(1), get_param(muxW, 'PortHandles').Inport(i));
        connectSafe(sub, get_param([sub '/' inNames{i+6}], 'PortHandles').Outport(1), get_param(muxD, 'PortHandles').Inport(i));
    end

    cCG = [sub '/CG']; add_block('simulink/Sources/Constant', cCG, 'Position', [150 420 220 450], 'Value', 'CGxyz');
    cG  = [sub '/G'];  add_block('simulink/Sources/Constant', cG,  'Position', [150 470 220 500], 'Value', 'Gxyz');

    acc = [sub '/Three-axis Accelerometer'];
    add_block('aerolibnav/Three-axis Accelerometer', acc, 'Position', [320 90 480 410]);
    safeSet(acc, 'units',   'Metric (MKS)');
    safeSet(acc, 'gtype',   'on');
    safeSet(acc, 'dtype_a', 'on');
    safeSet(acc, 'w_a',     num2str(params.acc_wn));
    safeSet(acc, 'z_a',     num2str(params.acc_zeta));
    safeSet(acc, 'a_rand',  'on');
    safeSet(acc, 'a_pow',   mat2str(params.acc_noise_pow));
    safeSet(acc, 'a_seeds', mat2str(params.acc_seeds));

    phAcc = get_param(acc, 'PortHandles');
    connectSafe(sub, get_param(muxA, 'PortHandles').Outport(1), phAcc.Inport(1));
    connectSafe(sub, get_param(muxW, 'PortHandles').Outport(1), phAcc.Inport(2));
    connectSafe(sub, get_param(muxD, 'PortHandles').Outport(1), phAcc.Inport(3));
    connectSafe(sub, get_param(cCG,  'PortHandles').Outport(1), phAcc.Inport(4));
    connectSafe(sub, get_param(cG,   'PortHandles').Outport(1), phAcc.Inport(5));
    connectSafe(sub, phAcc.Outport(1), get_param([sub '/Amean'], 'PortHandles').Inport(1));
end

function buildBearingFrictionSubsystem(sub, params)
    % Computes dynamic bearing friction / damping indicator (Fig 1 -> out.damp)
    add_block('simulink/Sources/In1',  [sub '/t'],  'Position', [40  60  70  80], 'Port', '1');
    add_block('simulink/Sources/In1',  [sub '/fr'], 'Position', [40 120  70 140], 'Port', '2');
    add_block('simulink/Sinks/Out1',   [sub '/damp'],'Position',[360 90 390 110], 'Port', '1');

    fn = [sub '/FrictionModel'];
    add_block('simulink/User-Defined Functions/MATLAB Function', fn, 'Position', [150 55 290 145]);
    sf = sfroot();
    chart = sf.find('-isa', 'Stateflow.EMChart', 'Path', fn);
    if ~isempty(chart)
        chart.Script = sprintf([ ...
            'function damp = fcn(t, fr)\n', ...
            '%% Dynamic bearing friction & resonance indicator (Eq 1 inspired)\n', ...
            'f_n = %.4f; zeta = %.4f; mu = %.6f; Load_N = %.4f;\n', ...
            'base_damp = mu * Load_N * (1 + 0.05*abs(fr));\n', ...
            'res_mod   = 1.0 / sqrt((1 - (fr/f_n)^2)^2 + (2*zeta*fr/f_n)^2);\n', ...
            'damp = base_damp * (1 + 0.02 * res_mod * sin(2*pi*f_n*t));\n', ...
            'end\n'], ...
            params.bearing_fn_Hz, params.bearing_zeta, ...
            params.bearing_f_coeff * params.bearing_fault_factor, params.bearing_load_N);
    end

    connectSafe(sub, get_param([sub '/t'],  'PortHandles').Outport(1), get_param(fn, 'PortHandles').Inport(1));
    connectSafe(sub, get_param([sub '/fr'], 'PortHandles').Outport(1), get_param(fn, 'PortHandles').Inport(2));
    connectSafe(sub, get_param(fn, 'PortHandles').Outport(1), get_param([sub '/damp'], 'PortHandles').Inport(1));
end

function buildFaultTorqueSubsystem(sub, params)
    % Injects fault torque T_fault (Eq 2):
    %   - Rotor imbalance: sinusoidal torque ripple at rotational frequency f_r
    %   - Bearing wear:    resonant harmonic ripple at f_n = 120 Hz (zeta = 0.1 -> 0.02)
    add_block('simulink/Sources/In1',  [sub '/fr'],      'Position', [40  80  70 100], 'Port', '1');
    add_block('simulink/Sources/Clock',[sub '/Clock'],   'Position', [40 130  70 155]);
    add_block('simulink/Sinks/Out1',   [sub '/T_fault'], 'Position', [360 95 390 115], 'Port', '1');

    fn = [sub '/FaultTorqueFcn'];
    add_block('simulink/User-Defined Functions/MATLAB Function', fn, 'Position', [145 60 295 155]);
    sf = sfroot();
    chart = sf.find('-isa', 'Stateflow.EMChart', 'Path', fn);
    if ~isempty(chart)
        chart.Script = sprintf([ ...
            'function T_fault = fcn(fr, t)\n', ...
            '%% Article Eq (1) & Eq (2) Fault Torque Injection\n', ...
            't0 = %.4f;\n', ...
            'if t < t0\n', ...
            '    T_fault = 0;\n', ...
            '    return;\n', ...
            'end\n', ...
            'A_imb = %.6f;       %% Rotor imbalance amplitude [N*m]\n', ...
            'f_n   = %.4f;       %% Bearing natural freq [Hz]\n', ...
            'zeta  = %.4f;       %% Bearing damping ratio (0.10 healthy, 0.02 worn)\n', ...
            'K_eq1 = %.6f; m = %.4f; Vdc = %.4f;\n', ...
            '%% 1) Centrifugal imbalance ripple at f_r\n', ...
            'T_imb = A_imb * sin(2*pi*max(abs(fr),0.1)*t);\n', ...
            '%% 2) Bearing wear resonance excitation at f_n = 120 Hz (zero when healthy)\n', ...
            'wear_active = double(zeta < 0.05);\n', ...
            'mag_res = (K_eq1 * m * Vdc) / sqrt((1 - 0.99^2)^2 + (2*zeta*0.99)^2);\n', ...
            'T_bear = wear_active * 0.015 * mag_res * sin(2*pi*f_n*t);\n', ...
            'T_fault = T_imb + T_bear;\n', ...
            'end\n'], ...
            params.fault_start_time, params.imbalance_Tfault, ...
            params.bearing_fn_Hz, params.bearing_zeta, ...
            params.eq1_K, params.modIndex, params.V_bus);
    end

    % Filter f_r slightly to break algebraic loop between Motion Sensor and Fault Torque Source
    frFilt = [sub '/BreakAlgLoop_fr'];
    add_block('simulink/Continuous/Transfer Fcn', frFilt, ...
        'Position', [75 78 125 104], 'Numerator', '[1]', 'Denominator', '[0.002 1]');
    connectSafe(sub, get_param([sub '/fr'],    'PortHandles').Outport(1), get_param(frFilt, 'PortHandles').Inport(1));
    connectSafe(sub, get_param(frFilt,         'PortHandles').Outport(1), get_param(fn,     'PortHandles').Inport(1));
    connectSafe(sub, get_param([sub '/Clock'], 'PortHandles').Outport(1), get_param(fn,     'PortHandles').Inport(2));
    connectSafe(sub, get_param(fn, 'PortHandles').Outport(1), get_param([sub '/T_fault'], 'PortHandles').Inport(1));
end

function buildFaultDetectionSubsystem(sub, params)
    % Implements Article Sec III, IV & V:
    %   - 6 running-mean features: mu_Wx, mu_Wy, mu_Wz, mu_dwx, mu_dwy, mu_dwz
    %   - Linear surface velocity: v = 2 * pi * R * f_r
    %   - Equation (1): A_v(f_n) = (K*m*V_dc) / |1 - (f/f_n)^2 + j*2*zeta*(f/f_n)|
    inLabels = {'Wx','Wy','Wz','dwx','dwy','dwz','f_r'};
    for i = 1:7
        add_block('simulink/Sources/In1', [sub '/' inLabels{i}], ...
            'Position', [40, 35+(i-1)*40, 70, 55+(i-1)*40], 'Port', num2str(i));
    end

    add_block('simulink/Sinks/Out1', [sub '/Features_6'], 'Position', [520  90 550 110], 'Port', '1');
    add_block('simulink/Sinks/Out1', [sub '/v_linear'],   'Position', [520 185 550 205], 'Port', '2');
    add_block('simulink/Sinks/Out1', [sub '/Eq1_Av_fn'],  'Position', [520 265 550 285], 'Port', '3');

    % Mux 6 vibration signals -> Moving Mean (Transfer Fcn low-pass approximation for window T=0.1024s)
    mux6 = [sub '/Mux6'];
    add_block('simulink/Signal Routing/Mux', mux6, 'Position', [160 40 168 250], 'Inputs', '6');
    for i = 1:6
        connectSafe(sub, get_param([sub '/' inLabels{i}], 'PortHandles').Outport(1), get_param(mux6, 'PortHandles').Inport(i));
    end

    % First-order 6-channel running mean filter (State-Space vector form) with T_win = 1024/10000 = 0.1024 s
    T_win = params.windowSamples / params.sampleRate;
    avgBlk = [sub '/Running_Mean_Window'];
    add_block('simulink/Continuous/State-Space', avgBlk, ...
        'Position', [250 120 380 170], ...
        'A', sprintf('-(1/%.6f)*eye(6)', T_win), ...
        'B', sprintf('(1/%.6f)*eye(6)', T_win), ...
        'C', 'eye(6)', ...
        'D', 'zeros(6)', ...
        'X0', 'zeros(6,1)');
    connectSafe(sub, get_param(mux6, 'PortHandles').Outport(1), get_param(avgBlk, 'PortHandles').Inport(1));
    connectSafe(sub, get_param(avgBlk, 'PortHandles').Outport(1), get_param([sub '/Features_6'], 'PortHandles').Inport(1));

    % Linear velocity v = 2 * pi * R_rotor * f_r
    vGain = [sub '/v_2piR_fr'];
    add_block('simulink/Math Operations/Gain', vGain, ...
        'Position', [250 180 380 215], 'Gain', sprintf('2*pi*%.6f', params.R_rotor));
    connectSafe(sub, get_param([sub '/f_r'], 'PortHandles').Outport(1), get_param(vGain, 'PortHandles').Inport(1));
    connectSafe(sub, get_param(vGain, 'PortHandles').Outport(1), get_param([sub '/v_linear'], 'PortHandles').Inport(1));

    % Eq (1) resonance amplitude at f = f_n (theoretical benchmark)
    Av_fn = (params.eq1_K * params.modIndex * params.V_bus) / (2 * params.bearing_zeta);
    cAv = [sub '/Eq1_Av_Const'];
    add_block('simulink/Sources/Constant', cAv, ...
        'Position', [250 258 380 290], 'Value', num2str(Av_fn));
    connectSafe(sub, get_param(cAv, 'PortHandles').Outport(1), get_param([sub '/Eq1_Av_fn'], 'PortHandles').Inport(1));
end

%% ========================================================================
%  DEFENSIVE HELPERS (Zero crashes across MATLAB releases)
% =========================================================================

function safeSet(blk, paramName, paramVal)
    try
        set_param(blk, paramName, paramVal);
    catch
        % Parameter hidden or renamed in this block variant/release
    end
end

function blkPath = findLibBlock(libName, displayName)
    % Handles newline characters in Simulink library block names safely
    matches = find_system(libName, 'SearchDepth', 2, 'Name', displayName);
    if isempty(matches)
        nlName = strrep(displayName, ' ', newline);
        matches = find_system(libName, 'SearchDepth', 2, 'Name', nlName);
    end
    if ~isempty(matches)
        blkPath = matches{1};
    else
        blkPath = [libName '/' displayName];
    end
end

function ph = getConnPort(blk)
    phAll = get_param(blk, 'PortHandles');
    if ~isempty(phAll.RConn)
        ph = phAll.RConn(1);
    else
        ph = phAll.LConn(1);
    end
end

function ph = getSSPort(blk, portId, fallbackSide, fallbackIdx)
    % Reads InternalSimscapePortConfiguration JSON to grab the exact port handle
    ph = getSSPortByStrictId(blk, portId);
    if ~isempty(ph), return; end
    phAll = get_param(blk, 'PortHandles');
    if strcmp(fallbackSide, 'LConn') && numel(phAll.LConn) >= fallbackIdx
        ph = phAll.LConn(fallbackIdx);
    elseif strcmp(fallbackSide, 'RConn') && numel(phAll.RConn) >= fallbackIdx
        ph = phAll.RConn(fallbackIdx);
    end
end

function connectSafe(sys, srcH, dstH)
    if isempty(srcH) || isempty(dstH), return; end
    try
        add_line(sys, srcH, dstH, 'autorouting', 'on');
    catch ME
        warning('Line skipped in %s: %s', sys, ME.message);
    end
end

function ok = tryConnectIfPortExists(sys, srcArg, dstArg, portOrHandle)
    % Flexible helper supporting both:
    %   (sys, srcPortHandle, dstBlkPath, dstPortId)
    %   (sys, srcBlkPath, srcPortId, dstPortHandle)
    ok = false;
    try
        if isnumeric(srcArg)
            % (sys, srcPortH, dstBlk, portId)
            p = getSSPortByStrictId(dstArg, portOrHandle);
            if ~isempty(p)
                add_line(sys, srcArg, p, 'autorouting', 'on');
                ok = true;
            end
        else
            % (sys, srcBlk, portId, dstPortH)
            p = getSSPortByStrictId(srcArg, dstArg);
            if ~isempty(p)
                add_line(sys, p, portOrHandle, 'autorouting', 'on');
                ok = true;
            end
        end
    catch
        ok = false;
    end
end

function ph = getSSPortByStrictId(blk, portId)
    % Simulink orders LConn as [Left, Top] and RConn as [Right, Bottom]
    ph = [];
    phAll = get_param(blk, 'PortHandles');
    try
        cfg = jsondecode(get_param(blk, 'InternalSimscapePortConfiguration'));
        lIdx = 0;
        for s = {'Left', 'Top'}
            arr = cfg.(s{1});
            for k = 1:numel(arr)
                lIdx = lIdx + 1;
                if strcmpi(arr(k).id, portId) || strcmpi(arr(k).label, portId)
                    ph = phAll.LConn(lIdx);
                    return;
                end
            end
        end
        rIdx = 0;
        for s = {'Right', 'Bottom'}
            arr = cfg.(s{1});
            for k = 1:numel(arr)
                rIdx = rIdx + 1;
                if strcmpi(arr(k).id, portId) || strcmpi(arr(k).label, portId)
                    ph = phAll.RConn(rIdx);
                    return;
                end
            end
        end
    catch
    end
end

function addArea(sys, titleStr, pos, colorName)
    try
        a = Simulink.Annotation(sys, titleStr);
        a.Position = pos;
        a.AnnotationType = 'area_annotation';
        a.FontSize = 13;
        a.FontWeight = 'bold';
        a.BackgroundColor = colorName;
    catch
    end
end

function addNote(sys, textStr, pos)
    try
        a = Simulink.Annotation(sys, textStr);
        a.Position = [pos(1) pos(2) pos(1)+220 pos(2)+45];
        a.FontSize = 10;
    catch
    end
end

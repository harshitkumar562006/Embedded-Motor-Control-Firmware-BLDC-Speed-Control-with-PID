% build_model.m - builds the Simulink model of the BLDC speed loop, runs the step test,
% and writes simulink_ref.csv.
%
% STATUS: NOT RUN by the author (no MATLAB licence was available while building this
% project).  It uses only standard Simulink blocks and was written to mirror
% ref_sim.py block by block.  If a block parameter name differs in your MATLAB version,
% the error message will point to the exact line.  The simulink_ref.csv committed in this
% folder was produced by ref_sim.py (the Python equivalent), NOT by this script.
%
% Needs: MATLAB + Simulink (R2016b or newer).  Control System Toolbox only if RETUNE = true.
% Run:   cd simulink ; build_model
%
% Model (DC-equivalent of a BLDC drive with an averaged inverter):
%   L di/dt = Vdc*duty - R*i - Ke*w        J dw/dt = Kt*i - B*w
% Controller: discrete PID, Ts = 1 ms, same equations as src/pid.c:
%   integral (backward Euler) clamped to [0,1]; D term on the measurement; output clamped to [0,1].

clear; clc;
mdl = 'bldc_pid';

%% ---- Motor + inverter parameters (must match src/config.h, plant.py, ref_sim.py)
Vdc = 24.0;      % V
R   = 1.2;       % ohm
L   = 1.0e-3;    % H
Ke  = 0.05;      % V*s/rad
Kt  = 0.05;      % N*m/A
J   = 2.0e-4;    % kg*m^2
B   = 1.0e-4;    % N*m*s/rad

%% ---- Controller parameters (must match src/config.h)
Ts  = 1.0e-3;    % s
Kp  = 0.0006;    % duty per rpm
Ki  = 0.0075;    % duty per (rpm*s)
Kd  = 2.0e-6;    % duty*s per rpm

%% ---- Optional: let MATLAB suggest gains for comparison (does NOT change Kp/Ki/Kd above)
RETUNE = false;
if RETUNE
    s = tf('s');
    G = Vdc*Kt*(60/(2*pi)) / ((L*s + R)*(J*s + B) + Kt*Ke);   % duty -> speed [rpm]
    C = pidtune(G, 'PID');
    fprintf('pidtune suggests Kp=%g Ki=%g Kd=%g (firmware uses Kp=%g Ki=%g Kd=%g)\n', ...
            C.Kp, C.Ki, C.Kd, Kp, Ki, Kd);
end

%% ---- Build the model
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
open_system(mdl);
add = @(src, name, varargin) add_block(src, [mdl '/' name], varargin{:});

% Set-point: 0 -> 1000 rpm at 0.1 s -> 2000 rpm at 1.0 s (two steps of 1000 rpm)
add('simulink/Sources/Step', 'Step1', 'Time', '0.1', 'Before', '0', 'After', '1000');
add('simulink/Sources/Step', 'Step2', 'Time', '1.0', 'Before', '0', 'After', '1000');
add('simulink/Math Operations/Sum', 'SumSP',  'Inputs', '++');
add('simulink/Math Operations/Sum', 'SumErr', 'Inputs', '+-');

% Speed measurement is sampled every Ts (like the ADC / timer capture in firmware)
add('simulink/Discrete/Zero-Order Hold', 'ZOH_speed', 'SampleTime', 'Ts');

% PID (same structure as src/pid.c)
add('simulink/Math Operations/Gain', 'GainKp', 'Gain', 'Kp');
add('simulink/Discrete/Discrete-Time Integrator', 'DTI_Ki', ...
    'IntegratorMethod', 'Integration: Backward Euler', 'gainval', 'Ki', 'SampleTime', 'Ts', ...
    'LimitOutput', 'on', 'UpperSaturationLimit', '1', 'LowerSaturationLimit', '0');   % anti-windup clamp
add('simulink/Discrete/Discrete Derivative', 'DerivMeas', 'SampleTime', 'Ts');          % (u[k]-u[k-1])/Ts
add('simulink/Math Operations/Gain', 'GainKd', 'Gain', '-Kd');                          % D on measurement
add('simulink/Math Operations/Sum', 'SumPID', 'Inputs', '+++');
add('simulink/Discontinuities/Saturation', 'SatDuty', 'UpperLimit', '1', 'LowerLimit', '0');

% Inverter (averaged): duty -> average voltage
add('simulink/Math Operations/Gain', 'GainVdc', 'Gain', 'Vdc');

% Motor electrical side:  L di/dt = V - Ke*w - R*i
add('simulink/Math Operations/Sum', 'SumV', 'Inputs', '+--');
add('simulink/Math Operations/Gain', 'GainInvL', 'Gain', '1/L');
add('simulink/Continuous/Integrator', 'IntI');
add('simulink/Math Operations/Gain', 'GainR', 'Gain', 'R');
add('simulink/Math Operations/Gain', 'GainKe', 'Gain', 'Ke');

% Motor mechanical side:  J dw/dt = Kt*i - B*w
add('simulink/Math Operations/Gain', 'GainKt', 'Gain', 'Kt');
add('simulink/Math Operations/Gain', 'GainB', 'Gain', 'B');
add('simulink/Math Operations/Sum', 'SumT', 'Inputs', '+-');
add('simulink/Math Operations/Gain', 'GainInvJ', 'Gain', '1/J');
add('simulink/Continuous/Integrator', 'IntW');
add('simulink/Math Operations/Gain', 'GainRpm', 'Gain', '60/(2*pi)');   % rad/s -> rpm

% Logging (sampled every Ts, same instants as the firmware control ticks)
logs = {'sp_log', 'speed_log', 'cur_log', 'duty_log'};
for k = 1:numel(logs)
    add('simulink/Sinks/To Workspace', ['To_' logs{k}], 'VariableName', logs{k}, ...
        'SaveFormat', 'Array', 'SampleTime', 'Ts');
end

% Wiring
ln = @(a, b) add_line(mdl, a, b, 'autorouting', 'on');
ln('Step1/1', 'SumSP/1');      ln('Step2/1', 'SumSP/2');
ln('SumSP/1', 'SumErr/1');     ln('ZOH_speed/1', 'SumErr/2');
ln('SumErr/1', 'GainKp/1');    ln('SumErr/1', 'DTI_Ki/1');
ln('ZOH_speed/1', 'DerivMeas/1');  ln('DerivMeas/1', 'GainKd/1');
ln('GainKp/1', 'SumPID/1');    ln('DTI_Ki/1', 'SumPID/2');    ln('GainKd/1', 'SumPID/3');
ln('SumPID/1', 'SatDuty/1');   ln('SatDuty/1', 'GainVdc/1');
ln('GainVdc/1', 'SumV/1');     ln('GainKe/1', 'SumV/2');      ln('GainR/1', 'SumV/3');
ln('SumV/1', 'GainInvL/1');    ln('GainInvL/1', 'IntI/1');
ln('IntI/1', 'GainR/1');       ln('IntI/1', 'GainKt/1');
ln('GainKt/1', 'SumT/1');      ln('GainB/1', 'SumT/2');
ln('SumT/1', 'GainInvJ/1');    ln('GainInvJ/1', 'IntW/1');
ln('IntW/1', 'GainKe/1');      ln('IntW/1', 'GainB/1');       ln('IntW/1', 'GainRpm/1');
ln('GainRpm/1', 'ZOH_speed/1');
ln('SumSP/1', 'To_sp_log/1');  ln('GainRpm/1', 'To_speed_log/1');
ln('IntI/1', 'To_cur_log/1');  ln('SatDuty/1', 'To_duty_log/1');

% Solver: fixed-step RK4 with 10 us step (the controller runs at 1 kHz inside it)
set_param(mdl, 'Solver', 'ode4', 'FixedStep', '1e-5', 'StopTime', '2');
try, Simulink.BlockDiagram.arrangeSystem(mdl); catch, end   % tidy layout (R2019b+), optional
save_system(mdl, fullfile(pwd, [mdl '.slx']));

%% ---- Run the step test and write the CSV (same columns as the Python reference)
simOut = sim(mdl);
sp    = simOut.get('sp_log');
speed = simOut.get('speed_log');
cur   = simOut.get('cur_log');
duty  = simOut.get('duty_log');
n = numel(sp);
t = (0:n-1)' * Ts;

fid = fopen('simulink_ref.csv', 'w');
fprintf(fid, 't_s,setpoint_rpm,speed_rpm,current_A,duty\n');
for k = 1:n
    fprintf(fid, '%.4f,%.1f,%.4f,%.5f,%.5f\n', t(k), sp(k), speed(k), cur(k), duty(k));
end
fclose(fid);
fprintf('Wrote simulink_ref.csv with %d rows (source: Simulink).\n', n);

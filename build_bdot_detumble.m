%% 1. CLEANUP & INITIALIZATION
close all; clear; clc;

% --- Simulation Parameters ---
modelName = 'CubeSat_ACS_Final_Verified';
T_sample = 0.1;       
T_sim = 1000;         

% --- CubeSat Physics (1U) ---
J = diag([0.002, 0.002, 0.002]); 
J_inv = inv(J);
Init_Quat = [1; 0; 0; 0];       
Init_Rates = [0.5; -0.5; 0.2]; % High initial tumble

% --- Controller Tuning ---
k_gain = 4e5;     
m_max = 0.2;      

% --- Environment ---
B_inertial = [2e-5; 0; 4e-5]; 

assignin('base', 'J', J);
assignin('base', 'J_inv', J_inv);
assignin('base', 'Init_Quat', Init_Quat);
assignin('base', 'Init_Rates', Init_Rates);
assignin('base', 'k_gain', k_gain);
assignin('base', 'm_max', m_max);
assignin('base', 'B_inertial', B_inertial);
assignin('base', 'T_sample', T_sample);

%% 2. CREATE MODEL
if bdIsLoaded(modelName), close_system(modelName, 0); end
new_system(modelName);
open_system(modelName);

set_param(modelName, 'SolverType', 'Fixed-step');
set_param(modelName, 'Solver', 'ode4'); 
set_param(modelName, 'FixedStep', 'T_sample');
set_param(modelName, 'StopTime', num2str(T_sim));

%% 3. ADD BLOCKS 
sf = sfroot;

% --- A. Normalization Block ---
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Norm_Quat']);
block_norm = sf.find('Path', [modelName '/Norm_Quat'], '-isa', 'Stateflow.EMChart');
block_norm.Script = sprintf([...
    'function q_clean = fcn(q)\n' ...
    '    q = q(:);\n' ...
    '    n = norm(q);\n' ...
    '    if n < 1e-6, n = 1; end\n' ...
    '    q_clean = q / n;\n' ...
    'end']);

% --- B. Dynamics Block ---
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/CubeSat_Dynamics']);
block_dynamics = sf.find('Path', [modelName '/CubeSat_Dynamics'], '-isa', 'Stateflow.EMChart');
block_dynamics.Script = sprintf([...
    'function [q_dot, w_dot] = fcn(q, w, Tau_ctrl, J, J_inv)\n' ...
    '    q = q(:); w = w(:); Tau_ctrl = Tau_ctrl(:);\n' ...
    '    %% Kinematics\n' ...
    '    q_dot = 0.5 * [ -q(2)*w(1) - q(3)*w(2) - q(4)*w(3);\n' ...
    '                     q(1)*w(1) - q(4)*w(2) + q(3)*w(3);\n' ...
    '                     q(4)*w(1) + q(1)*w(2) - q(2)*w(3);\n' ...
    '                    -q(3)*w(1) + q(2)*w(2) + q(1)*w(3) ];\n' ...
    '    %% Dynamics\n' ...
    '    H = J * w;\n' ...
    '    w_dot = J_inv * (Tau_ctrl - cross(w, H));\n' ...
    'end']);

% --- C. Integrators ---
add_block('simulink/Continuous/Integrator', [modelName '/Int_Rates']);
set_param([modelName '/Int_Rates'], 'InitialCondition', 'Init_Rates');

add_block('simulink/Continuous/Integrator', [modelName '/Int_Quat']);
set_param([modelName '/Int_Quat'], 'InitialCondition', 'Init_Quat');

% --- D. Sensor (Frame Rotation) ---
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Mag_Sensor']);
block_sensor = sf.find('Path', [modelName '/Mag_Sensor'], '-isa', 'Stateflow.EMChart');
block_sensor.Script = sprintf([...
    'function B_body = fcn(B_inertial, q)\n' ...
    '    %% Rotate Inertial Field into Body Frame\n' ...
    '    q0 = q(1); q1 = q(2); q2 = q(3); q3 = q(4);\n' ...
    '    R = [1-2*(q2^2+q3^2),   2*(q1*q2+q0*q3),   2*(q1*q3-q0*q2);\n' ...
    '         2*(q1*q2-q0*q3),   1-2*(q1^2+q3^2),   2*(q2*q3+q0*q1);\n' ...
    '         2*(q1*q3+q0*q2),   2*(q2*q3-q0*q1),   1-2*(q1^2+q2^2)];\n' ...
    '    B_body = R * B_inertial;\n' ...
    'end']);

% --- E. Controller (B-Dot) ---
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Flight_Software']);
block_ctrl = sf.find('Path', [modelName '/Flight_Software'], '-isa', 'Stateflow.EMChart');
block_ctrl.Script = sprintf([...
    'function Tau_cmd = fcn(B_body, w, k, m_max)\n' ...
    '    B_body = B_body(:); w = w(:);\n' ...
    '    B_dot_est = cross(B_body, w);\n' ...
    '    m_cmd = -k * B_dot_est;\n' ...
    '    for i=1:3, m_cmd(i) = max(min(m_cmd(i), m_max), -m_max); end\n' ...
    '    Tau_cmd = cross(m_cmd, B_body);\n' ...
    'end']);

% --- F. Diagnostics ---
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Diagnostics']);
block_diag = sf.find('Path', [modelName '/Diagnostics'], '-isa', 'Stateflow.EMChart');
block_diag.Script = sprintf([...
    'function [w_norm, KE] = fcn(w, J)\n' ...
    '    w = w(:);\n' ...
    '    w_norm = norm(w);\n' ...
    '    KE = 0.5 * (w'' * J * w);\n' ...
    'end']);

% --- G. Sources & Sinks ---
add_block('simulink/Sinks/Scope', [modelName '/Results']);
set_param([modelName '/Results'], 'NumInputPorts', '2'); 

add_block('simulink/Sources/Constant', [modelName '/Const_B']);
set_param([modelName '/Const_B'], 'Value', 'B_inertial');
add_block('simulink/Sources/Constant', [modelName '/Const_J']);
set_param([modelName '/Const_J'], 'Value', 'J');
add_block('simulink/Sources/Constant', [modelName '/Const_Jinv']);
set_param([modelName '/Const_Jinv'], 'Value', 'J_inv');
add_block('simulink/Sources/Constant', [modelName '/Const_K']);
set_param([modelName '/Const_K'], 'Value', 'k_gain');
add_block('simulink/Sources/Constant', [modelName '/Const_Mmax']);
set_param([modelName '/Const_Mmax'], 'Value', 'm_max');

%% 4. FORCE DIMENSIONS (The Safe Method)

% Norm Block
vars = {'q', 'q_clean'};
sizes = {'[4 1]', '[4 1]'};
for i=1:length(vars)
    d = block_norm.find('-isa','Stateflow.Data','Name',vars{i});
    if ~isempty(d), d.Props.Array.Size = sizes{i}; end
end

% Dynamics Block
vars = {'q', 'w', 'Tau_ctrl', 'J', 'J_inv', 'q_dot', 'w_dot'};
sizes = {'[4 1]', '[3 1]', '[3 1]', '[3 3]', '[3 3]', '[4 1]', '[3 1]'};
for i=1:length(vars)
    d = block_dynamics.find('-isa','Stateflow.Data','Name',vars{i});
    if ~isempty(d), d.Props.Array.Size = sizes{i}; end
end

% Sensor Block
vars = {'B_inertial', 'q', 'B_body'};
sizes = {'[3 1]', '[4 1]', '[3 1]'};
for i=1:length(vars)
    d = block_sensor.find('-isa','Stateflow.Data','Name',vars{i});
    if ~isempty(d), d.Props.Array.Size = sizes{i}; end
end

% Controller Block
vars = {'B_body', 'w', 'k', 'm_max', 'Tau_cmd'};
sizes = {'[3 1]', '[3 1]', '[1 1]', '[1 1]', '[3 1]'};
for i=1:length(vars)
    d = block_ctrl.find('-isa','Stateflow.Data','Name',vars{i});
    if ~isempty(d), d.Props.Array.Size = sizes{i}; end
end

% Diagnostics Block
vars = {'w', 'J', 'w_norm', 'KE'};
sizes = {'[3 1]', '[3 3]', '[1 1]', '[1 1]'};
for i=1:length(vars)
    d = block_diag.find('-isa','Stateflow.Data','Name',vars{i});
    if ~isempty(d), d.Props.Array.Size = sizes{i}; end
end

%% 5. WIRE IT UP
% Norm Loop
add_line(modelName, 'Int_Quat/1', 'Norm_Quat/1');
add_line(modelName, 'Norm_Quat/1', 'CubeSat_Dynamics/1');
add_line(modelName, 'Norm_Quat/1', 'Mag_Sensor/2');

% Dynamics & Integrators
add_line(modelName, 'CubeSat_Dynamics/1', 'Int_Quat/1');
add_line(modelName, 'CubeSat_Dynamics/2', 'Int_Rates/1');
add_line(modelName, 'Int_Rates/1', 'CubeSat_Dynamics/2');
add_line(modelName, 'Const_J/1', 'CubeSat_Dynamics/4');
add_line(modelName, 'Const_Jinv/1', 'CubeSat_Dynamics/5');

% Sensor & Ctrl
add_line(modelName, 'Const_B/1', 'Mag_Sensor/1');
add_line(modelName, 'Mag_Sensor/1', 'Flight_Software/1');
add_line(modelName, 'Int_Rates/1', 'Flight_Software/2');
add_line(modelName, 'Const_K/1', 'Flight_Software/3');
add_line(modelName, 'Const_Mmax/1', 'Flight_Software/4');
add_line(modelName, 'Flight_Software/1', 'CubeSat_Dynamics/3');

% Diagnostics
add_line(modelName, 'Int_Rates/1', 'Diagnostics/1');
add_line(modelName, 'Const_J/1', 'Diagnostics/2');
add_line(modelName, 'Diagnostics/1', 'Results/1'); 
add_line(modelName, 'Diagnostics/2', 'Results/2');

%% 6. RUN
Simulink.BlockDiagram.arrangeSystem(modelName);
save_system(modelName);
fprintf('SUCCESS: Model Built without errors. Running...\n');
set_param(modelName, 'SimulationCommand', 'Update');
sim(modelName);
open_system([modelName '/Results']);
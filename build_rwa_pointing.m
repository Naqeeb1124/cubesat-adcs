%% 1. CLEANUP & INITIALIZATION
close all; clear; clc;

% --- Simulation Parameters ---
modelName = 'CubeSat_RWA_Simple';
T_sample = 0.01;
T_sim = 100;

% --- Physics Constants ---
J_body = diag([0.002, 0.002, 0.002]); 
J_inv = inv(J_body);
J_w_val = 1e-5;
J_wheel = diag([J_w_val, J_w_val, J_w_val]); 
J_wheel_inv = inv(J_wheel);

% --- Controller Gains ---
Kp = 3.2e-4;   
Kd = 2.88e-3;   
Tau_Max = 1e-3; 

% --- Initial Conditions ---
Init_Quat = [0; 1; 0; 0];         % 180 deg error
Init_Rates = [0.1; -0.1; 0.05];   % Tumble
Init_Wheel_Speed = [0; 0; 0];     % Stopped

% --- Push to Workspace ---
assignin('base', 'J_body', J_body);
assignin('base', 'J_inv', J_inv);
assignin('base', 'J_wheel', J_wheel);
assignin('base', 'J_wheel_inv', J_wheel_inv);
assignin('base', 'Init_Quat', Init_Quat);
assignin('base', 'Init_Rates', Init_Rates);
assignin('base', 'Init_Wheel_Speed', Init_Wheel_Speed);
assignin('base', 'Kp', Kp);
assignin('base', 'Kd', Kd);
assignin('base', 'Tau_Max', Tau_Max);
assignin('base', 'T_sample', T_sample);

%% 2. CREATE MODEL
if bdIsLoaded(modelName), close_system(modelName, 0); end
new_system(modelName);
open_system(modelName);

set_param(modelName, 'SolverType', 'Fixed-step');
set_param(modelName, 'Solver', 'ode4'); 
set_param(modelName, 'FixedStep', 'T_sample');
set_param(modelName, 'StopTime', num2str(T_sim));

%% 3. DEFINE SCRIPTS (Using String Arrays - Safe & Clean)
% Controller Script
script_ctrl = [
    "function tau_w = fcn(q, w, Kp, Kd, tau_max)"
    "    % Define output immediately to prevent errors"
    "    tau_w = zeros(3,1);"
    "    q = q(:); w = w(:);"
    "    "
    "    % Error calc"
    "    qe = q;"
    "    if qe(1) < 0"
    "        qe = -qe;"
    "    end"
    "    "
    "    % PD Control"
    "    e_vec = qe(2:4);"
    "    tau_body_cmd = -Kp * e_vec - Kd * w;"
    "    tau_w_raw = -tau_body_cmd;"
    "    "
    "    % Saturation"
    "    for i=1:3"
    "        tau_w(i) = max(min(tau_w_raw(i), tau_max), -tau_max);"
    "    end"
    "end"
];

% Dynamics Script
script_dyn = [
    "function [q_dot, w_dot, Om_dot] = fcn(q, w, Om, tau_w, J, J_inv, Jw, Jw_inv)"
    "    q = q(:); w = w(:); Om = Om(:); tau_w = tau_w(:);"
    "    "
    "    % Kinematics"
    "    q_dot = 0.5 * [ -q(2)*w(1) - q(3)*w(2) - q(4)*w(3);"
    "                     q(1)*w(1) - q(4)*w(2) + q(3)*w(3);"
    "                     q(4)*w(1) + q(1)*w(2) - q(2)*w(3);"
    "                    -q(3)*w(1) + q(2)*w(2) + q(1)*w(3) ];"
    "    "
    "    % Dynamics"
    "    H = J*w + Jw*Om;"
    "    w_dot = J_inv * ( -tau_w - cross(w, H) );"
    "    Om_dot = Jw_inv * tau_w;"
    "end"
];

% Norm Script
script_norm = [
    "function q_clean = fcn(q)"
    "    q = q(:);"
    "    n = norm(q);"
    "    if n < 1e-12, n = 1; end"
    "    q_clean = q / n;"
    "end"
];

% Diagnostics Script
script_diag = [
    "function [w_norm, H_norm] = fcn(w, Om, J, Jw)"
    "    w = w(:); Om = Om(:);"
    "    H = J*w + Jw*Om;"
    "    w_norm = norm(w);"
    "    H_norm = norm(H);"
    "end"
];

%% 4. BUILD BLOCKS
sf = sfroot;

% --- Controller Block ---
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/RWA_Controller']);
blk = sf.find('Path', [modelName '/RWA_Controller'], '-isa', 'Stateflow.EMChart');
blk.Script = char(join(script_ctrl, newline));

% --- Dynamics Block ---
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Spacecraft_Dynamics']);
blk = sf.find('Path', [modelName '/Spacecraft_Dynamics'], '-isa', 'Stateflow.EMChart');
blk.Script = char(join(script_dyn, newline));

% --- Norm Block ---
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Norm_Quat']);
blk = sf.find('Path', [modelName '/Norm_Quat'], '-isa', 'Stateflow.EMChart');
blk.Script = char(join(script_norm, newline));

% --- Diagnostics Block ---
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Diagnostics']);
blk = sf.find('Path', [modelName '/Diagnostics'], '-isa', 'Stateflow.EMChart');
blk.Script = char(join(script_diag, newline));

% --- Integrators ---
add_block('simulink/Continuous/Integrator', [modelName '/Int_Rates']);
set_param([modelName '/Int_Rates'], 'InitialCondition', 'Init_Rates');

add_block('simulink/Continuous/Integrator', [modelName '/Int_Quat']);
set_param([modelName '/Int_Quat'], 'InitialCondition', 'Init_Quat');

add_block('simulink/Continuous/Integrator', [modelName '/Int_Wheels']);
set_param([modelName '/Int_Wheels'], 'InitialCondition', 'Init_Wheel_Speed');

% --- Scopes ---
add_block('simulink/Sinks/Scope', [modelName '/System_State']);
set_param([modelName '/System_State'], 'NumInputPorts', '2'); 

add_block('simulink/Sinks/Scope', [modelName '/Conservation_Check']);
set_param([modelName '/Conservation_Check'], 'NumInputPorts', '2');

% --- Constants ---
consts = {'Kp','Kd','Tau_Max','J_body','J_inv','J_wheel','J_wheel_inv'};
blk_names = {'Const_Kp','Const_Kd','Const_TauMax','Const_J','Const_Jinv','Const_Jw','Const_Jwinv'};
for i=1:length(consts)
    add_block('simulink/Sources/Constant', [modelName '/' blk_names{i}]);
    set_param([modelName '/' blk_names{i}], 'Value', consts{i});
end

%% 5. WIRE IT UP
% Norm
add_line(modelName, 'Int_Quat/1', 'Norm_Quat/1');

% Controller Inputs
add_line(modelName, 'Norm_Quat/1', 'RWA_Controller/1'); 
add_line(modelName, 'Int_Rates/1', 'RWA_Controller/2'); 
add_line(modelName, 'Const_Kp/1', 'RWA_Controller/3');
add_line(modelName, 'Const_Kd/1', 'RWA_Controller/4');
add_line(modelName, 'Const_TauMax/1', 'RWA_Controller/5');

% Dynamics Inputs
add_line(modelName, 'Norm_Quat/1', 'Spacecraft_Dynamics/1'); 
add_line(modelName, 'Int_Rates/1', 'Spacecraft_Dynamics/2'); 
add_line(modelName, 'Int_Wheels/1', 'Spacecraft_Dynamics/3'); 
add_line(modelName, 'RWA_Controller/1', 'Spacecraft_Dynamics/4'); 
add_line(modelName, 'Const_J/1', 'Spacecraft_Dynamics/5');
add_line(modelName, 'Const_Jinv/1', 'Spacecraft_Dynamics/6');
add_line(modelName, 'Const_Jw/1', 'Spacecraft_Dynamics/7');
add_line(modelName, 'Const_Jwinv/1', 'Spacecraft_Dynamics/8');

% Integrator Loops
add_line(modelName, 'Spacecraft_Dynamics/1', 'Int_Quat/1');
add_line(modelName, 'Spacecraft_Dynamics/2', 'Int_Rates/1');
add_line(modelName, 'Spacecraft_Dynamics/3', 'Int_Wheels/1');

% Scopes
add_line(modelName, 'Int_Rates/1', 'Diagnostics/1');
add_line(modelName, 'Int_Wheels/1', 'Diagnostics/2');
add_line(modelName, 'Const_J/1', 'Diagnostics/3');
add_line(modelName, 'Const_Jw/1', 'Diagnostics/4');

add_line(modelName, 'Norm_Quat/1', 'System_State/1');    
add_line(modelName, 'Int_Wheels/1', 'System_State/2');   

add_line(modelName, 'Diagnostics/1', 'Conservation_Check/1'); 
add_line(modelName, 'Diagnostics/2', 'Conservation_Check/2'); 

%% 6. RUN
Simulink.BlockDiagram.arrangeSystem(modelName);
save_system(modelName);
fprintf('SUCCESS: Model Built. Running...\n');
set_param(modelName, 'SimulationCommand', 'Update');
sim(modelName);

open_system([modelName '/System_State']);
open_system([modelName '/Conservation_Check']);
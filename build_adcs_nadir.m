%% 1. CLEANUP & INITIALIZATION
close all; clear; clc;

% --- Simulation Parameters ---
modelName = 'CubeSat_ADCS_Nadir';
T_sample = 0.1;        
T_sim = 5000;          % 5000s = ~1.5 orbits

% --- Physics Constants (1U CubeSat) ---
J_body = diag([0.002, 0.002, 0.002]); 
J_inv = inv(J_body);

% --- Reaction Wheels ---
J_w_val = 1e-5;
J_wheel = diag([J_w_val, J_w_val, J_w_val]); 
J_wheel_inv = inv(J_wheel);

% --- Magnetorquers ---
Max_Dipole = 0.2;      
K_desat = 1e4;         

% --- Orbit / Environment ---
B_mag = 40e-6;         
n_orbit = 0.0011;      % Orbital Rate (rad/s)

% --- Initial Conditions ---
Init_Quat = [1; 0; 0; 0];         % Start aligned
Init_Rates = [0.0; -n_orbit; 0.0];% Start matching orbit pitch
Init_Wheel_Speed = [0; 0; 0];     

% --- Controller Gains (Nadir Pointing) ---
% We tune these to track a moving target
Kp = 5e-4;   
Kd = 8e-3;   
Tau_Max = 1e-3; 

% --- Workspace Push ---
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
assignin('base', 'B_mag', B_mag);
assignin('base', 'n_orbit', n_orbit);
assignin('base', 'Max_Dipole', Max_Dipole);
assignin('base', 'K_desat', K_desat);

%% 2. CREATE MODEL
if bdIsLoaded(modelName), close_system(modelName, 0); end
new_system(modelName);
open_system(modelName);
set_param(modelName, 'SolverType', 'Fixed-step');
set_param(modelName, 'Solver', 'ode4'); 
set_param(modelName, 'FixedStep', 'T_sample');
set_param(modelName, 'StopTime', num2str(T_sim));
% Save data to Workspace for the animation script
set_param(modelName, 'ReturnWorkspaceOutputs', 'on'); 

%% 3. DEFINE SCRIPTS

% --- 1. Environment (Same as before) ---
script_env = [
    "function B_body = fcn(q, t, B_mag, n)"
    "    % Simple Rotating Magnetic Field Model"
    "    B_inertial = B_mag * [cos(n*t); sin(n*t); 0.5*sin(2*n*t)];"
    "    "
    "    q_conj = [q(1); -q(2); -q(3); -q(4)];"
    "    dcm = [1-2*(q(3)^2+q(4)^2), 2*(q(2)*q(3)+q(1)*q(4)), 2*(q(2)*q(4)-q(1)*q(3));"
    "           2*(q(2)*q(3)-q(1)*q(4)), 1-2*(q(2)^2+q(4)^2), 2*(q(3)*q(4)+q(1)*q(2));"
    "           2*(q(2)*q(4)+q(1)*q(3)), 2*(q(3)*q(4)-q(1)*q(2)), 1-2*(q(2)^2+q(3)^2)];"
    "    B_body = dcm * B_inertial;"
    "end"
];

% --- 2. Mag Control (Same as before) ---
script_mag = [
    "function [tau_mag, m_cmd] = fcn(B_body, w, Om, J, Jw, K, m_max)"
    "    H_total = J*w + Jw*Om;"
    "    m_ideal = -K * cross(H_total, B_body);"
    "    m_cmd = zeros(3,1);"
    "    for i=1:3, m_cmd(i) = max(min(m_ideal(i), m_max), -m_max); end"
    "    tau_mag = cross(m_cmd, B_body);"
    "end"
];

% --- 3. RW Control (UPDATED FOR NADIR POINTING) ---
% KEY CHANGE: This block now accepts time 't' and orbit rate 'n'
% It calculates a target quaternion that rotates with the orbit.
script_rw = [
    "function tau_w = fcn(q, w, t, n, Kp, Kd, tau_max)"
    "    tau_w = zeros(3,1);"
    "    q = q(:); w = w(:);"
    "    "
    "    % 1. GENERATE MOVING TARGET (NADIR)"
    "    % To point at Earth, we must pitch at rate 'n'"
    "    % Angle theta = n * t"
    "    theta = n * t;"
    "    "
    "    % Target Quaternion: Rotation about Y-axis by theta"
    "    % (This assumes Y-axis is perpendicular to orbit plane)"
    "    qt = [cos(theta/2); 0; sin(theta/2); 0];"
    "    "
    "    % 2. CALCULATE ERROR QUATERNION"
    "    % q_err = q_target_conjugate * q_current"
    "    qt_c = [qt(1); -qt(2); -qt(3); -qt(4)];"
    "    "
    "    % Quaternion Multiplication"
    "    qe = zeros(4,1);"
    "    qe(1) = qt_c(1)*q(1) - qt_c(2)*q(2) - qt_c(3)*q(3) - qt_c(4)*q(4);"
    "    qe(2) = qt_c(1)*q(2) + qt_c(2)*q(1) + qt_c(3)*q(4) - qt_c(4)*q(3);"
    "    qe(3) = qt_c(1)*q(3) - qt_c(2)*q(4) + qt_c(3)*q(1) + qt_c(4)*q(2);"
    "    qe(4) = qt_c(1)*q(4) + qt_c(2)*q(3) - qt_c(3)*q(2) + qt_c(4)*q(1);"
    "    "
    "    % Shortest path check"
    "    if qe(1) < 0, qe = -qe; end"
    "    "
    "    % 3. TARGET ANGULAR VELOCITY"
    "    % We don't want to stop (w=0), we want to pitch (w = [0; n; 0])"
    "    w_targ = [0; n; 0];"
    "    w_err = w - w_targ;"
    "    "
    "    % 4. PD CONTROL"
    "    e_vec = qe(2:4);"
    "    tau_body_cmd = -Kp * e_vec - Kd * w_err;"
    "    "
    "    tau_w_raw = -tau_body_cmd;"
    "    for i=1:3, tau_w(i) = max(min(tau_w_raw(i), tau_max), -tau_max); end"
    "end"
];

% --- 4. Dynamics (Same as before) ---
script_dyn = [
    "function [q_dot, w_dot, Om_dot] = fcn(q, w, Om, tau_w, tau_mag, J, J_inv, Jw, Jw_inv)"
    "    q = q(:); w = w(:); Om = Om(:); tau_w = tau_w(:); tau_mag = tau_mag(:);"
    "    q_dot = 0.5 * [ -q(2)*w(1) - q(3)*w(2) - q(4)*w(3);"
    "                     q(1)*w(1) - q(4)*w(2) + q(3)*w(3);"
    "                     q(4)*w(1) + q(1)*w(2) - q(2)*w(3);"
    "                    -q(3)*w(1) + q(2)*w(2) + q(1)*w(3) ];"
    "    H = J*w + Jw*Om;"
    "    w_dot = J_inv * ( -tau_w + tau_mag - cross(w, H) );"
    "    Om_dot = Jw_inv * tau_w;"
    "end"
];

% --- 5. Norm Helper ---
script_norm = [
    "function q_clean = fcn(q)"
    "    q = q(:); n = norm(q); if n < 1e-12, n = 1; end; q_clean = q / n;"
    "end"
];

%% 4. BUILD BLOCKS
sf = sfroot;
% Add Blocks
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Environment']);
sf.find('Path', [modelName '/Environment'], '-isa', 'Stateflow.EMChart').Script = char(join(script_env, newline));

add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Mag_Control']);
sf.find('Path', [modelName '/Mag_Control'], '-isa', 'Stateflow.EMChart').Script = char(join(script_mag, newline));

add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/RW_Control']);
sf.find('Path', [modelName '/RW_Control'], '-isa', 'Stateflow.EMChart').Script = char(join(script_rw, newline));

add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Dynamics']);
sf.find('Path', [modelName '/Dynamics'], '-isa', 'Stateflow.EMChart').Script = char(join(script_dyn, newline));

add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Norm']);
sf.find('Path', [modelName '/Norm'], '-isa', 'Stateflow.EMChart').Script = char(join(script_norm, newline));

% Integrators
add_block('simulink/Continuous/Integrator', [modelName '/Int_q']);
set_param([modelName '/Int_q'], 'InitialCondition', 'Init_Quat');

add_block('simulink/Continuous/Integrator', [modelName '/Int_w']);
set_param([modelName '/Int_w'], 'InitialCondition', 'Init_Rates');

add_block('simulink/Continuous/Integrator', [modelName '/Int_Om']);
set_param([modelName '/Int_Om'], 'InitialCondition', 'Init_Wheel_Speed');

% Sources
add_block('simulink/Sources/Clock', [modelName '/Clock']);
consts = {'B_mag','n_orbit','J_body','J_inv','J_wheel','J_wheel_inv','Kp','Kd','Tau_Max','K_desat','Max_Dipole'};
for i=1:length(consts)
    add_block('simulink/Sources/Constant', [modelName '/' consts{i}]); 
    set_param([modelName '/' consts{i}], 'Value', consts{i}); 
end

% Sinks (Logging)
add_block('simulink/Sinks/To Workspace', [modelName '/Q_Log']);
set_param([modelName '/Q_Log'], 'SaveFormat', 'Array');

%% 5. WIRE IT UP
% Norm
add_line(modelName, 'Int_q/1', 'Norm/1');

% Environment
add_line(modelName, 'Norm/1', 'Environment/1');     
add_line(modelName, 'Clock/1', 'Environment/2');    
add_line(modelName, 'B_mag/1', 'Environment/3');
add_line(modelName, 'n_orbit/1', 'Environment/4');

% RW Control (UPDATED WIRING)
add_line(modelName, 'Norm/1', 'RW_Control/1');      % q
add_line(modelName, 'Int_w/1', 'RW_Control/2');     % w
add_line(modelName, 'Clock/1', 'RW_Control/3');     % t (NEW)
add_line(modelName, 'n_orbit/1', 'RW_Control/4');   % n (NEW)
add_line(modelName, 'Kp/1', 'RW_Control/5');
add_line(modelName, 'Kd/1', 'RW_Control/6');
add_line(modelName, 'Tau_Max/1', 'RW_Control/7');

% Mag Control
add_line(modelName, 'Environment/1', 'Mag_Control/1'); 
add_line(modelName, 'Int_w/1', 'Mag_Control/2');       
add_line(modelName, 'Int_Om/1', 'Mag_Control/3');      
add_line(modelName, 'J_body/1', 'Mag_Control/4');
add_line(modelName, 'J_wheel/1', 'Mag_Control/5');
add_line(modelName, 'K_desat/1', 'Mag_Control/6');
add_line(modelName, 'Max_Dipole/1', 'Mag_Control/7');

% Dynamics
add_line(modelName, 'Norm/1', 'Dynamics/1');        
add_line(modelName, 'Int_w/1', 'Dynamics/2');       
add_line(modelName, 'Int_Om/1', 'Dynamics/3');      
add_line(modelName, 'RW_Control/1', 'Dynamics/4');  
add_line(modelName, 'Mag_Control/1', 'Dynamics/5'); 
add_line(modelName, 'J_body/1', 'Dynamics/6');
add_line(modelName, 'J_inv/1', 'Dynamics/7');
add_line(modelName, 'J_wheel/1', 'Dynamics/8');
add_line(modelName, 'J_wheel_inv/1', 'Dynamics/9');

% Loops
add_line(modelName, 'Dynamics/1', 'Int_q/1');
add_line(modelName, 'Dynamics/2', 'Int_w/1');
add_line(modelName, 'Dynamics/3', 'Int_Om/1');

% Logger
add_line(modelName, 'Norm/1', 'Q_Log/1');

%% 6. RUN
Simulink.BlockDiagram.arrangeSystem(modelName);
save_system(modelName);
fprintf('SUCCESS: Nadir Pointing Model Built.\n');
fprintf('Running simulation for 5000 seconds...\n');

% Run Simulation
simOut = sim(modelName);

fprintf('DONE. Now run the Animation Script!\n');
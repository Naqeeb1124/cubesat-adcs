%% MASTER SCRIPT: CubeSat ADCS & Animation
% 1. Cleans environment
% 2. Builds the Full ADCS Model (Wheels + Magnetorquers)
% 3. Runs the Simulation
% 4. Animates the Result in 3D

%% 1. CLEANUP & INITIALIZATION
close all; clear; clc; bdclose('all');

% --- Configuration ---
modelName = 'CubeSat_Master_Build';
T_sample = 0.1;
T_sim = 2000;          % 2000s is enough to see the stabilization

% --- Physics Constants ---
J_body = diag([0.002, 0.002, 0.002]); 
J_inv = inv(J_body);
J_wheel = diag([1e-5, 1e-5, 1e-5]); 
J_wheel_inv = inv(J_wheel);

% --- Controller Gains ---
Kp = 3.2e-4;   
Kd = 2.88e-3;   
Tau_Max = 1e-3;
K_desat = 1e4;         % Magnetorquer Gain
Max_Dipole = 0.2;      
B_mag = 40e-6;         % Earth Mag Field Strength
n_orbit = 0.0011;      % Orbital Rate

% --- Initial Conditions ---
Init_Quat = [0; 1; 0; 0];         % 180 deg error
Init_Rates = [0.05; -0.05; 0.02]; % Initial Tumble
Init_Wheel_Speed = [0; 0; 0];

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
assignin('base', 'B_mag', B_mag);
assignin('base', 'n_orbit', n_orbit);
assignin('base', 'Max_Dipole', Max_Dipole);
assignin('base', 'K_desat', K_desat);

%% 2. DEFINE SYSTEM SCRIPTS (The Math)
% Environment (Mag Field)
script_env = [
    "function B_body = fcn(q, t, B_mag, n)"
    "    B_inertial = B_mag * [cos(n*t); sin(n*t); 0.5*sin(2*n*t)];"
    "    q_conj = [q(1); -q(2); -q(3); -q(4)];"
    "    dcm = [1-2*(q(3)^2+q(4)^2), 2*(q(2)*q(3)+q(1)*q(4)), 2*(q(2)*q(4)-q(1)*q(3));"
    "           2*(q(2)*q(3)-q(1)*q(4)), 1-2*(q(2)^2+q(4)^2), 2*(q(3)*q(4)+q(1)*q(2));"
    "           2*(q(2)*q(4)+q(1)*q(3)), 2*(q(3)*q(4)-q(1)*q(2)), 1-2*(q(2)^2+q(3)^2)];"
    "    B_body = dcm * B_inertial;"
    "end"];

% Magnetorquer Control
script_mag = [
    "function [tau_mag, m_cmd] = fcn(B_body, w, Om, J, Jw, K, m_max)"
    "    H_total = J*w + Jw*Om;"
    "    m_ideal = -K * cross(H_total, B_body);"
    "    m_cmd = zeros(3,1);"
    "    for i=1:3, m_cmd(i) = max(min(m_ideal(i), m_max), -m_max); end"
    "    tau_mag = cross(m_cmd, B_body);"
    "end"];

% Reaction Wheel Control
script_rw = [
    "function tau_w = fcn(q, w, Kp, Kd, tau_max)"
    "    tau_w = zeros(3,1); q = q(:); w = w(:);"
    "    qe = q; if qe(1) < 0, qe = -qe; end"
    "    e_vec = qe(2:4);"
    "    tau_body_cmd = -Kp * e_vec - Kd * w;"
    "    tau_w_raw = -tau_body_cmd;"
    "    for i=1:3, tau_w(i) = max(min(tau_w_raw(i), tau_max), -tau_max); end"
    "end"];

% Dynamics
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
    "end"];

% Norm Helper
script_norm = [
    "function q_clean = fcn(q)"
    "    q = q(:); n = norm(q); if n < 1e-12, n = 1; end; q_clean = q / n;"
    "end"];

%% 3. BUILD SIMULINK MODEL
new_system(modelName);
open_system(modelName);
set_param(modelName, 'Solver', 'ode4', 'FixedStep', 'T_sample', 'StopTime', num2str(T_sim));

sf = sfroot;
% Helper to add MATLAB Function blocks
add_blk = @(name, s) (sf.find('Path', [modelName '/' name], '-isa', 'Stateflow.EMChart').Script = char(join(s, newline)));

add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Environment']); add_blk('Environment', script_env);
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Mag_Control']); add_blk('Mag_Control', script_mag);
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/RW_Control']);  add_blk('RW_Control', script_rw);
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Dynamics']);    add_blk('Dynamics', script_dyn);
add_block('simulink/User-Defined Functions/MATLAB Function', [modelName '/Norm']);        add_blk('Norm', script_norm);

% Add Integrators
add_block('simulink/Continuous/Integrator', [modelName '/Int_q']); set_param([modelName '/Int_q'], 'InitialCondition', 'Init_Quat');
add_block('simulink/Continuous/Integrator', [modelName '/Int_w']); set_param([modelName '/Int_w'], 'InitialCondition', 'Init_Rates');
add_block('simulink/Continuous/Integrator', [modelName '/Int_Om']); set_param([modelName '/Int_Om'], 'InitialCondition', 'Init_Wheel_Speed');

% Add Constants & Clock
add_block('simulink/Sources/Clock', [modelName '/Clock']);
consts = {'B_mag','n_orbit','J_body','J_inv','J_wheel','J_wheel_inv','Kp','Kd','Tau_Max','K_desat','Max_Dipole'};
for i=1:length(consts), add_block('simulink/Sources/Constant', [modelName '/' consts{i}]); set_param([modelName '/' consts{i}], 'Value', consts{i}); end

% Add Data Logger (The Fix!)
add_block('simulink/Sinks/To Workspace', [modelName '/Q_Logger']);
set_param([modelName '/Q_Logger'], 'VariableName', 'Q_Log', 'SaveFormat', 'Array', 'SampleTime', '-1');

% Wire Connections
add_line(modelName, 'Int_q/1', 'Norm/1');
add_line(modelName, 'Norm/1', 'Environment/1'); add_line(modelName, 'Clock/1', 'Environment/2'); add_line(modelName, 'B_mag/1', 'Environment/3'); add_line(modelName, 'n_orbit/1', 'Environment/4');
add_line(modelName, 'Norm/1', 'RW_Control/1'); add_line(modelName, 'Int_w/1', 'RW_Control/2'); add_line(modelName, 'Kp/1', 'RW_Control/3'); add_line(modelName, 'Kd/1', 'RW_Control/4'); add_line(modelName, 'Tau_Max/1', 'RW_Control/5');
add_line(modelName, 'Environment/1', 'Mag_Control/1'); add_line(modelName, 'Int_w/1', 'Mag_Control/2'); add_line(modelName, 'Int_Om/1', 'Mag_Control/3'); add_line(modelName, 'J_body/1', 'Mag_Control/4'); add_line(modelName, 'J_wheel/1', 'Mag_Control/5'); add_line(modelName, 'K_desat/1', 'Mag_Control/6'); add_line(modelName, 'Max_Dipole/1', 'Mag_Control/7');
add_line(modelName, 'Norm/1', 'Dynamics/1'); add_line(modelName, 'Int_w/1', 'Dynamics/2'); add_line(modelName, 'Int_Om/1', 'Dynamics/3'); add_line(modelName, 'RW_Control/1', 'Dynamics/4'); add_line(modelName, 'Mag_Control/1', 'Dynamics/5'); add_line(modelName, 'J_body/1', 'Dynamics/6'); add_line(modelName, 'J_inv/1', 'Dynamics/7'); add_line(modelName, 'J_wheel/1', 'Dynamics/8'); add_line(modelName, 'J_wheel_inv/1', 'Dynamics/9');
add_line(modelName, 'Dynamics/1', 'Int_q/1'); add_line(modelName, 'Dynamics/2', 'Int_w/1'); add_line(modelName, 'Dynamics/3', 'Int_Om/1');

% Wire Logger
add_line(modelName, 'Norm/1', 'Q_Logger/1');

%% 4. RUN SIMULATION
Simulink.BlockDiagram.arrangeSystem(modelName);
fprintf('Building Complete. Running Simulation...\n');
sim(modelName);

%% 5. ANIMATION
fprintf('Starting 3D Animation...\n');
if ~exist('Q_Log', 'var'), error('No data logged!'); end

fig = figure('Color','k','Name','CubeSat ADCS Visualization');
axis equal; grid on; hold on;
axis([-1.5 1.5 -1.5 1.5 -1.5 1.5]);
view(135, 30);
xlabel('X'); ylabel('Y'); zlabel('Z');
set(gca, 'Color', 'k', 'XColor', 'w', 'YColor', 'w', 'ZColor', 'w');

% Cube Geometry
v = [-0.5 -0.5 -0.5; 0.5 -0.5 -0.5; 0.5 0.5 -0.5; -0.5 0.5 -0.5; -0.5 -0.5  0.5; 0.5 -0.5  0.5; 0.5 0.5  0.5; -0.5 0.5  0.5];
f = [1 2 3 4; 2 6 7 3; 4 3 7 8; 1 5 8 4; 1 2 6 5; 5 6 7 8];
colors = [0.8 0.8 0.8; 0.2 0.2 0.8; 0.2 0.2 0.8; 0.8 0.8 0.8; 0.8 0.8 0.8; 1.0 0.8 0.0];
h = patch('Vertices', v, 'Faces', f, 'FaceVertexCData', colors, 'FaceColor','flat', 'EdgeColor','k', 'LineWidth', 1.5);

% Animation Loop
Q_Data = Q_Log; 
[n_steps, ~] = size(Q_Data);
step_skip = max(1, floor(n_steps / 300)); % Aim for 300 frames

title_h = title('Initializing...', 'Color', 'w');
for i = 1:step_skip:n_steps
    if ~isvalid(fig), break; end
    q = Q_Data(i, :); q = q / norm(q);
    w=q(1); x=q(2); y=q(3); z=q(4);
    R = [1-2*(y^2+z^2), 2*(x*y-z*w), 2*(x*z+y*w); 2*(x*y+z*w), 1-2*(x^2+z^2), 2*(y*z-x*w); 2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x^2+y^2)];
    set(h, 'Vertices', (R * v')');
    set(title_h, 'String', sprintf('Time: %.1f s', i*T_sample));
    drawnow limitrate;
end
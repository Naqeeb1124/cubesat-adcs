%% 3D CUBESAT ANIMATION
% Run this AFTER the simulation is complete.
% It assumes 'q' is logged. If not, we run the sim and capture it.

fprintf('Running Simulation for Animation...\n');
simOut = sim(modelName); % Capture output

% Extract Data
% (Assumes you have a "To Workspace" or we scrape from Scope logs if available.
% For simplicity, let's just re-run the dynamics function briefly in a loop 
% OR just rely on the fact that Simulink logs states by default in 'xout'.)

try
    % Try to get quaternion from the Integrator state log
    qs = simOut.xout.get('Int_q').Values.Data;
    ts = simOut.xout.get('Int_q').Values.Time;
catch
    error('Could not find logged data. Make sure "Save State" is enabled in Integrator block.');
end

figure('Color','k','Name','CubeSat Attitude');
axis equal; grid on; hold on;
axis([-1.5 1.5 -1.5 1.5 -1.5 1.5]);
view(135, 30);
xlabel('X'); ylabel('Y'); zlabel('Z');
set(gca, 'Color', 'k', 'XColor', 'w', 'YColor', 'w', 'ZColor', 'w');

% Define Cube Vertices (1U Size)
v = [-0.5 -0.5 -0.5; 0.5 -0.5 -0.5; 0.5 0.5 -0.5; -0.5 0.5 -0.5; ...
     -0.5 -0.5  0.5; 0.5 -0.5  0.5; 0.5 0.5  0.5; -0.5 0.5  0.5];
f = [1 2 3 4; 2 6 7 3; 4 3 7 8; 1 5 8 4; 1 2 6 5; 5 6 7 8];
colors = [0.9 0.9 0.9; 1 0 0; 0 1 0; 0 0 1; 1 1 0; 0 1 1]; % Faces

% Patch Object
h = patch('Vertices', v, 'Faces', f, 'FaceVertexCData', colors, ...
          'FaceColor','flat', 'EdgeColor','k', 'LineWidth', 2);

% Animation Loop
step = 10; % Skip frames for speed
for i = 1:step:length(ts)
    q_curr = qs(i, :); % [w x y z] or [x y z w] depending on Simulink ver
    % Normalize
    q_curr = q_curr / norm(q_curr);
    
    % Convert Quat to Rotation Matrix
    % (Assuming [w, x, y, z] convention from Integrator)
    w=q_curr(1); x=q_curr(2); y=q_curr(3); z=q_curr(4);
    R = [1-2*(y^2+z^2), 2*(x*y-z*w),   2*(x*z+y*w);
         2*(x*y+z*w),   1-2*(x^2+z^2), 2*(y*z-x*w);
         2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x^2+y^2)];
     
    % Rotate Vertices
    v_rotated = (R * v')';
    
    % Update Plot
    set(h, 'Vertices', v_rotated);
    title(sprintf('Time: %.1f s', ts(i)), 'Color', 'w');
    drawnow;
end
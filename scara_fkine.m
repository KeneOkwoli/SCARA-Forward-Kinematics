% P2_Task 2 - Kenechukwu Okwoli - 23010818

function T = scara_fkine(theta1, theta2, d5)
 
% Inputs:
%   theta1 - Joint 1 angle in radians (revolute)
%   theta2 - Joint 2 angle in radians (revolute)
%   d5     - Joint 3 prismatic displacement in metres (0 to 0.2m)

% Output:
%   T - 4x4 transformation matrix

% DH Parameters:
%   Link 1: a=0.3, alpha=0,   d=0.3,  theta=theta1 (revolute)
%   Link 2: a=0.3, alpha=pi,  d=0.06, theta=theta2 (revolute)
%   Link 3: a=0,   alpha=0,   d=d5 (0.2),   theta=0 (prismatic)


% Input validation
if d5 < 0 || d5 > 0.2
    error('d5 must be between 0 and 0.2 metres');
end


% Define links using DH parameters
L1 = Link([0, 0.3,  0.3, 0,  0], 'standard'); % Revolute joint 1
L2 = Link([0, 0.06, 0.3, pi, 0], 'standard'); % Revolute joint 2
L3 = Link([0, 0,    0,   0,  1], 'standard'); % Prismatic joint 3


% Build SerialLink robot model
scara = SerialLink([L1, L2, L3], 'name', 'SCARA Robot');

% Compute forward kinematics and convert to 4x4 matrix
q = [theta1, theta2, d5];
T = double(scara.fkine(q));

% Display results
fprintf('\n--- Forward Kinematics Result ---\n');
fprintf('theta1 = %.4f rad | theta2 = %.4f rad | d5 = %.4f m\n', theta1, theta2, d5);
fprintf('Transformation Matrix T:\n');
disp(T);
fprintf('End Effector Position:\n');
fprintf('  x = %.4f m\n', T(1,4));
fprintf('  y = %.4f m\n', T(2,4));
fprintf('  z = %.4f m\n', T(3,4));

end
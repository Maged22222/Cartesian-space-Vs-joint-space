%% Setup
clc;
clear;
close all;

% Define waypoints and times (example values)
waypoints = [0.6 0.5 0 ; -0.2 0 -0.25 ; 0.6 0.3 1]; % Example waypoints

waypointTimes = [0 2 4 ]; % Time at each waypoint
waypointAccelTimes = [0.5 0.5 ]; % Acceleration time for each segment

% Define home joint angles (example values)
jointAnglesHome = [0 0 0 0 0 0]; % Home configuration for PUMA

% Load PUMA robot model
puma = loadrobot('puma560', 'DataFormat', 'row');

% Define end effector name
eeName = 'link7';

% Plot waypoints
figure, hold on;
plot3(waypoints(1,:), waypoints(2,:), waypoints(3,:), 'ko:', 'LineWidth', 2);
title('Path points');
xlabel('X [m]');
ylabel('Y [m]');
zlabel('Z [m]');
grid on;
view([45 45]);

% Define IK solver
ik = inverseKinematics('RigidBodyTree', puma);
ikWeights = [1 1 1 1 1 1];

% Use a small sample time for this example
ts = 0.02;
trajTimes = 0:ts:waypointTimes(end);

% Initialize matrices for plots
numJoints = numel(puma.homeConfiguration);
qTask = zeros(numJoints, numel(trajTimes)); % Derived joint angles in task space trajectory
posJoint = zeros(3, numel(trajTimes)); % Derived end effector positions in joint space trajectory
% Define threshold for small angles
angleThreshold = 0.0001;
%% Create and evaluate a task space trajectory
ikInitGuess = jointAnglesHome;
ikInitGuess(ikInitGuess > pi) = ikInitGuess(ikInitGuess > pi) - 2*pi;
ikInitGuess(ikInitGuess < -pi) = ikInitGuess(ikInitGuess < -pi) + 2*pi;

disp('Running task space trajectory generation and evaluation...');
tic;

% Trajectory generation
[posTask, velTask, accelTask] = trapveltraj(waypoints, numel(trajTimes), ...
  'AccelTime', repmat(waypointAccelTimes, [3 1]), ...
  'EndTime', repmat(diff(waypointTimes), [3 1]));

% Trajectory evaluation
for idx = 1:numel(trajTimes)
  % Solve IK
  tgtPose = trvec2tform(posTask(:, idx)');
  [config, info] = ik(eeName, tgtPose, ikWeights, ikInitGuess);
  ikInitGuess = config;
  qTask(:, idx) = config;
end
% Set small angles to zero
qTask(abs(qTask) < angleThreshold) = 0;
taskTime = toc;
disp(['Task space trajectory time : ' num2str(taskTime) ' s']);

%% Create and evaluate a joint space trajectory
ikInitGuess = jointAnglesHome;
ikInitGuess(ikInitGuess > pi) = ikInitGuess(ikInitGuess > pi) - 2*pi;
ikInitGuess(ikInitGuess < -pi) = ikInitGuess(ikInitGuess < -pi) + 2*pi;

disp('Running joint space trajectory generation and evaluation...');
tic;

% Solve IK for all waypoints
numWaypoints = size(waypoints, 2);
jointWaypoints = zeros(numJoints, numWaypoints);
for idx = 1:numWaypoints
  tgtPose = trvec2tform(waypoints(:, idx)');
  [config, info] = ik(eeName, tgtPose, ikWeights, ikInitGuess);
  ikInitGuess = config;
  jointWaypoints(:, idx) = config';
end

% Trajectory Generation
[qJoint, qdJoint, qddJoint] = trapveltraj(jointWaypoints, numel(trajTimes), ...
  'AccelTime', repmat(waypointAccelTimes, [numJoints 1]), ...
  'EndTime', repmat(diff(waypointTimes), [numJoints 1]));

% Set small angles to zero
qJoint(abs(qJoint) < angleThreshold) = 0;

% Trajectory evaluation (only needed to find end effector position)
for idx = 1:numel(trajTimes)
  eeTform = getTransform(puma, qJoint(:, idx)', eeName);
  posJoint(:, idx) = tform2trvec(eeTform)';
end

jointTime = toc;
disp(['Joint space trajectory time : ' num2str(jointTime) ' s']);

%% Check Joint Limits
for idx = 1:numJoints
  joint = puma.Bodies{idx}.Joint;
  limits = joint.PositionLimits;
  if any(qTask(idx, :) < limits(1)) || any(qTask(idx, :) > limits(2))
      disp(['Joint ' num2str(idx) ' exceeds limits in task space trajectory.']);
  end
  if any(qJoint(idx, :) < limits(1)) || any(qJoint(idx, :) > limits(2))
      disp(['Joint ' num2str(idx) ' exceeds limits in joint space trajectory.']);
  end
end

%% Create comparison plots
% Compare trajectories in Cartesian space
close all;
figure, hold on;
plot3(posTask(1,:), posTask(2,:), posTask(3,:), 'b-');
plot3(posJoint(1,:), posJoint(2,:), posJoint(3,:), 'r--');
plot3(waypoints(1,:), waypoints(2,:), waypoints(3,:), 'ko', 'LineWidth', 2);
title('Path comparsion');
xlabel('X [m]');
ylabel('Y [m]');
zlabel('Z [m]');
legend('Caresian space path', 'Joint space path', 'intermediate points');
grid on;
view([45 45]);

% Compare joint angles
for idx = 1:numJoints
  figure, hold on;
  plot(trajTimes, qTask(idx, :), 'b-');
  plot(trajTimes, qJoint(idx, :), 'r-');
  for wIdx = 1:numWaypoints
      xline(waypointTimes(wIdx), 'k--');
  end
  title(['Joint ' num2str(idx) ' Path']);
  xlabel('Time [s]');
  ylabel('Joint position [rad]');
  legend('Caresian space path', 'Joint space path');
end
function export_samples(n)
% Random configurations with the stand-ins' tool0 pose and collision results,
% for compare.py. Columns: q(6), tool0 pose (12, row-wise), self, env.
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'standins'));
addpath(fullfile(getenv('SRC_DIR'), 'manipulator'));
robot = loadrobot('universalUR5');
setUpCollisionDetection(robot);
ground = collisionBox(1.2, 1.2, 0.01);           % scene of main.m
ground.Pose = trvec2tform([0 0 -0.1]);
ball = collisionSphere(0.05);
ball.Pose = trvec2tform([0.3 0 0.3]);
rand('twister', 1);
rows = zeros(n, 20);
for i = 1:n
    q = 2*pi*(2*rand(1, 6) - 1);
    T = getTransform(robot, q, 'tool0')(1:3, :)';
    rows(i, :) = [q, T(:)', checkCollision(robot, q, {ground; ball})];
end
dlmwrite(fullfile(getenv('OUT_DIR'), 'samples.csv'), rows, 'precision', '%.17g');
end

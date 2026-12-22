function T = bodyTransforms(robot, q)
% Forward kinematics: 4x4xN poses of all bodies in the robot base frame.
n = numel(robot.Bodies);
T = zeros(4, 4, n);
j = 0;
for i = 1:n
    b = robot.Bodies{i};
    A = b.Origin;
    if ~isempty(b.Axis)
        j = j + 1;
        A = A * axang2tform([b.Axis, q(j)]);
    end
    if b.Parent > 0
        A = T(:, :, b.Parent) * A;
    end
    T(:, :, i) = A;
end
end

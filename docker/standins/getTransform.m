function T = getTransform(robot, q, bodyName)
all = bodyTransforms(robot, q);
k = find(cellfun(@(b) strcmp(b.Name, bodyName), robot.Bodies));
T = all(:, :, k);
end

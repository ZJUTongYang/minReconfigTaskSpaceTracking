function g = collisionCylinder(r, len)
g = struct('Type', 'cylinder', 'Size', [r len], 'Pose', eye(4));
end

function g = collisionBox(x, y, z)
g = struct('Type', 'box', 'Size', [x y z], 'Pose', eye(4));
end

function isColliding = checkCollision(robot, q, env, varargin)
% Stand-in for checkCollision: [self collision, collision with env].
% A body is not tested against its own parent (assumed to be the toolbox default).
T = bodyTransforms(robot, q);
shapes = {};
owner = [];
for i = 1:numel(robot.Bodies)
    c = robot.Bodies{i}.Collisions;
    for k = 1:numel(c)
        g = c{k};
        g.Pose = T(:, :, i) * g.Pose;
        shapes{end+1} = g; %#ok<AGROW>
        owner(end+1) = i; %#ok<AGROW>
    end
end
isColliding = [false, false];
for a = 1:numel(shapes)
    for b = a+1:numel(shapes)
        related = owner(a) == owner(b) ...
            || robot.Bodies{owner(b)}.Parent == owner(a) ...
            || robot.Bodies{owner(a)}.Parent == owner(b);
        if ~related && shapesCollide(shapes{a}, shapes{b})
            isColliding(1) = true;
        end
    end
    for k = 1:numel(env)
        if shapesCollide(shapes{a}, env{k})
            isColliding(2) = true;
        end
    end
end
end

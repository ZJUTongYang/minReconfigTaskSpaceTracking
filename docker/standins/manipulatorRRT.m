function p = manipulatorRRT(robot, env)
% Stand-in for the toolbox's bidirectional RRT planner (see plan.m).
p = struct('Robot', robot, 'Env', {env}, 'MaxConnectionDistance', 0.1, ...
    'ValidationDistance', 0.01, 'MaxIterations', 10000);
end

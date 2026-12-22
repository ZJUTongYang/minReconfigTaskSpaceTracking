function q = homeConfiguration(robot)
q = zeros(1, sum(cellfun(@(b) ~isempty(b.Axis), robot.Bodies)));
end

function path = plan(planner, startConfig, goalConfig)
% Bidirectional RRT with the connect heuristic (Kuffner & LaValle 2000), the
% algorithm the toolbox documents for manipulatorRRT. The random stream is not
% MATLAB's, so the reconfiguration motion differs from the authors' one.
% analyticUR5IK.m returns angles in [0, 2*pi), outside the elbow's +-pi range;
% such joints are first moved by 2*pi into their limits. Without this the elbow
% would have to fold through pi, where the arm always hits itself.
lim = zeros(0, 2);
for i = 1:numel(planner.Robot.Bodies)
    lim = [lim; planner.Robot.Bodies{i}.Limits]; %#ok<AGROW>
end
startConfig = intoLimits(startConfig, lim);
goalConfig = intoLimits(goalConfig, lim);
if any(checkCollision(planner.Robot, startConfig, planner.Env)) || ...
        any(checkCollision(planner.Robot, goalConfig, planner.Env))
    error('plan: start or goal configuration is in collision');
end
tree = {startConfig, goalConfig};
parent = {0, 0};
a = 1;
for it = 1:planner.MaxIterations
    b = 3 - a;
    q = lim(:, 1)' + rand(1, size(lim, 1)) .* diff(lim, 1, 2)';
    [tree{a}, parent{a}, new] = extend(planner, tree{a}, parent{a}, q);
    if new > 0
        target = tree{a}(new, :);
        while true
            [tree{b}, parent{b}, k, reached] = extend(planner, tree{b}, parent{b}, target);
            if reached
                ends = [0 0];
                ends(a) = new;
                ends(b) = k;
                path = [flipud(branch(tree{1}, parent{1}, ends(1))); ...
                    branch(tree{2}, parent{2}, ends(2))(2:end, :)];
                return;
            elseif k == 0
                break;
            end
        end
    end
    a = b;
end
error('plan: no path found in %d iterations', planner.MaxIterations);
end

function q = intoLimits(q, lim)
q = q - 2*pi*(q > lim(:, 2)') + 2*pi*(q < lim(:, 1)');
end

function [tree, parent, idx, reached] = extend(planner, tree, parent, q)
[d, near] = min(sqrt(sum((tree - q).^2, 2)));
reached = false;
idx = near;
if d < 1e-12
    reached = true;
    return;
end
step = min(1, planner.MaxConnectionDistance/d);
new = tree(near, :) + step*(q - tree(near, :));
if step == 1, new = q; end
if ~edgeIsFree(planner, tree(near, :), new)
    idx = 0;
    return;
end
tree(end+1, :) = new;
parent(end+1) = near;
idx = size(tree, 1);
reached = step == 1;
end

function p = branch(tree, parent, k)
p = zeros(0, size(tree, 2));
while k > 0
    p(end+1, :) = tree(k, :); %#ok<AGROW>
    k = parent(k);
end
end

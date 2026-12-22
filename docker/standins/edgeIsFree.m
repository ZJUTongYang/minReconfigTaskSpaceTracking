function ok = edgeIsFree(planner, a, b)
% Check a straight joint-space edge every ValidationDistance (end included).
n = max(1, ceil(norm(b - a)/planner.ValidationDistance));
ok = false;
for i = 1:n
    if any(checkCollision(planner.Robot, a + (b - a)*i/n, planner.Env))
        return;
    end
end
ok = true;
end

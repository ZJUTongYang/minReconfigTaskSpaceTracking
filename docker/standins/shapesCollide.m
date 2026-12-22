function [hit, d] = shapesCollide(a, b)
% GJK distance between two convex shapes (box, sphere, solid cylinder).
% Spheres are treated as points plus a radius. d is 0 on overlap.
margin = 0;
if strcmp(a.Type, 'sphere'), margin = margin + a.Size; end
if strcmp(b.Type, 'sphere'), margin = margin + b.Size; end
if nargout < 2 && norm(a.Pose(1:3,4) - b.Pose(1:3,4)) > reach(a) + reach(b)
    hit = false;                       % bounding spheres are apart
    return;
end
v = a.Pose(1:3,4) - b.Pose(1:3,4);
if norm(v) < 1e-12, v = [1; 0; 0]; end
W = zeros(3, 0);
for it = 1:100
    w = support(a, -v) - support(b, v);
    if nargout < 2 && v'*w > margin*norm(v)
        hit = false;                   % v is a separating direction
        return;
    end
    if v'*v - v'*w <= 1e-10*(v'*v) && it > 1
        break;
    end
    [v, W] = closest([W, w]);
    if norm(v) < 1e-9
        v = [0; 0; 0];
        break;
    end
end
d = max(0, norm(v) - margin);
hit = d <= 0;
end

function r = reach(s)
switch s.Type
    case 'sphere',   r = s.Size;
    case 'cylinder', r = norm([s.Size(1), s.Size(2)/2]);
    otherwise,       r = norm(s.Size)/2;
end
end

function p = support(s, dir)
R = s.Pose(1:3, 1:3);
u = R' * dir;
switch s.Type
    case 'sphere'
        x = [0; 0; 0];
    case 'cylinder'
        n = norm(u(1:2));
        x = [0; 0; sign(u(3))*s.Size(2)/2];
        if n > 1e-14
            x(1:2) = s.Size(1)*u(1:2)/n;
        end
    otherwise
        x = sign(u) .* s.Size(:)/2;
end
p = R*x + s.Pose(1:3, 4);
end

function [v, W] = closest(P)
% Point of the simplex conv(P) nearest the origin, and the vertices carrying it.
n = size(P, 2);
best = inf;
v = P(:, end);
W = P(:, end);
persistent subsets
if isempty(subsets)
    subsets = arrayfun(@(k) find(bitget(k, 1:4)), 1:15, 'UniformOutput', false);
end
for mask = 1:2^n-1
    S = P(:, subsets{mask});
    m = size(S, 2);
    if m == 1
        l = 1;
    else
        E = S(:, 2:end) - S(:, 1);
        G = E'*E;
        if rcond(G) < 1e-13, continue; end
        t = -G \ (E'*S(:, 1));
        l = [1 - sum(t); t];
        if any(l < 0), continue; end
    end
    x = S*l;
    if x'*x < best
        best = x'*x;
        v = x;
        W = S;
    end
end
end

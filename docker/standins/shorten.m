function path = shorten(planner, path, numIter)
% Random shortcutting between two points on the path, numIter attempts.
for it = 1:numIter
    n = size(path, 1);
    if n < 3, return; end
    s = sort(1 + rand(1, 2)*(n - 1));
    i = floor(s(1));
    j = min(n - 1, floor(s(2)));
    if i == j, continue; end
    p = path(i, :) + (s(1) - i)*(path(i+1, :) - path(i, :));
    q = path(j, :) + (s(2) - j)*(path(j+1, :) - path(j, :));
    if edgeIsFree(planner, p, q)
        path = [path(1:i, :); p; q; path(j+1:end, :)];
        path(find(all(abs(diff(path)) < 1e-12, 2)) + 1, :) = [];
    end
end
end

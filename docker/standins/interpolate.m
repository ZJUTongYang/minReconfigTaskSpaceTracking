function out = interpolate(planner, path)
% Points at most ValidationDistance apart along the path.
out = path(1, :);
for i = 2:size(path, 1)
    n = max(1, ceil(norm(path(i, :) - path(i-1, :))/planner.ValidationDistance));
    out = [out; path(i-1, :) + (1:n)'/n*(path(i, :) - path(i-1, :))]; %#ok<AGROW>
end
end

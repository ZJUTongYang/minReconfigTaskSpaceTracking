function h = show(obj, q, varargin)
% Stand-in for show: robot as a stick figure, obstacles as surfaces.
persistent robotLine
if isa(obj, 'StandInRobot')
    T = bodyTransforms(obj, q);
    P = [zeros(3, 1), squeeze(T(1:3, 4, 3)), ...
        T(1:3, 4, 4), T(1:3, 4, 4) + T(1:3, 1:3, 4)*[0; 0; 0.425], ...
        T(1:3, 4, 5), squeeze(T(1:3, 4, [6 7 8 10]))];
    if ~isempty(robotLine) && ishghandle(robotLine)
        delete(robotLine);
    end
    robotLine = plot3(P(1, :), P(2, :), P(3, :), '-', 'Color', [0.35 0.35 0.35], 'LineWidth', 5);
    h = robotLine;
    return;
end
switch obj.Type
    case 'sphere'
        [x, y, z] = sphere(16);
        S = obj.Size*[x(:) y(:) z(:)]';
        m = size(x);
    otherwise
        x = [-1 1 1 -1 -1]/2;
        S = [obj.Size(1)*[x x]; obj.Size(2)*[-1 -1 1 1 -1 -1 -1 1 1 -1]/2; ...
            obj.Size(3)*[ones(1, 5) -ones(1, 5)]/2];
        m = [5 2];
end
S = obj.Pose(1:3, 1:3)*S + obj.Pose(1:3, 4);
h = surf(reshape(S(1, :), m), reshape(S(2, :), m), reshape(S(3, :), m), ...
    'FaceColor', [0.85 0.4 0], 'EdgeColor', 'none');
end

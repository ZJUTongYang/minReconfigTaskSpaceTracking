function run_case_study()
% Runs the authors' main.m unmodified (GNU Octave + docker/standins), then
% checks its result. Environment: OUT_DIR (outputs), SRC_DIR (repository).
warning('off', 'Octave:shadowed-function');
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, 'standins'));
addpath(fullfile(here, 'headless'));
cd(getenv('SRC_DIR'));
set(0, 'defaultfigurevisible', 'off');
setenv('T_START', sprintf('%.3f', time()));

main;                                  % clears this workspace, then fills it

fprintf('\n[demo] main.m finished in %.0f s\n', time() - str2double(getenv('T_START')));
out = getenv('OUT_DIR');

%% Waypoints, IK solutions and states
nIk = arrayfun(@(i) size(vertices(i).gIK_, 1), 1:numel(vertices));
allColours = [];
for i = 1:numel(vertices)
    allColours = [allColours; vertices(i).gIK_(:, 1)]; %#ok<AGROW>
end
fprintf('[demo] waypoints: %d, collision-free IK solutions: %d (min %d, max %d per waypoint)\n', ...
    numel(vertices), sum(nIk), min(nIk), max(nIk));
fprintf('[demo] continuous joint-space states (colours): %d, path segments: %d\n', ...
    numel(unique(allColours)), size(nodes, 1));
for c = unique(allColours)'
    w = find(arrayfun(@(i) any(vertices(i).gIK_(:, 1) == c), 1:numel(vertices)));
    fprintf('[demo]   colour %d: waypoints %d-%d (%d)\n', c, w(1), w(end), numel(w));
end
runs = solution([true, diff(solution) ~= 0]);
fprintf('[demo] colours used by main.m: %s\n', strjoin(arrayfun(@num2str, runs, 'UniformOutput', false), ' -> '));

%% Minimum number of reconfigurations, four ways
% The solvers count the initial choice as 1, so reconfigurations = cost - 1.
nMain = numel(runs) - 1;
[tDP, sDP] = timed(@lineSolver, nodes);
[tG, sG] = timed(@newLineSolver, nodes);
[tA, sA] = timed(@allGreedySolution, nodes);
nDP = switches(sDP);
nG = switches(sG);
nA = switches(sA);
nInd = independentMinimum(vertices, epsilon_cont);
fprintf('[demo] reconfigurations: main.m %d | DP %d (%d optimal, %.1f ms) | greedy %d (%d optimal, %.1f ms) | all-greedy min %d | independent %d\n', ...
    nMain, min(nDP), size(sDP, 1), 1e3*tDP, min(nG), size(sG, 1), 1e3*tG, min(nA), nInd);
fprintf('[demo] same optimal set from DP and greedy: %d\n', ...
    isequal(unique(sDP(:, 2:end), 'rows'), unique(sG(:, 2:end), 'rows')));
fprintf('[demo] all %d "switch only when forced" sequences (%.1f ms): %d to %d reconfigurations, mean %.2f\n', ...
    size(sA, 1), 1e3*tA, min(nA), max(nA), mean(nA));

%% Tracking accuracy at the task waypoints
tracked = ctrlpoints(ctrlpoints(:, 7) ~= -1, 1:6);
err = [0 0];
covered = size(tracked, 1) == numel(vertices);
for i = 1:min(size(tracked, 1), numel(vertices))
    D = getTransform(ur5, tracked(i, :), 'ee_link') - vertices(i).ee_pose_;
    err = max(err, [norm(D(1:3, 4)), norm(D(1:3, 1:3))]);
end
fprintf('[demo] tracked waypoints: %d of %d, worst position error %.2g m, worst rotation error %.2g\n', ...
    size(tracked, 1), numel(vertices), err(1), err(2));

%% Final trajectory (reported only)
hits = 0;
for i = 1:size(jointConfigArray, 1)
    hits = hits + any(checkCollision(ur5, jointConfigArray(i, 1:6), env));
end
arc = 0;                               % jointCubic.m: 0.4 rad/s over joints 1-5
for i = 2:size(ctrlpoints, 1)
    arc = arc + norm(wrapToPi(ctrlpoints(i, 1:5) - ctrlpoints(i-1, 1:5)));
end
fprintf('[demo] final trajectory: %d samples, %.1f s at 0.4 rad/s, %d samples in collision, largest joint step %.3f rad\n', ...
    size(jointConfigArray, 1), arc/0.4, hits, max(max(abs(diff(jointConfigArray(:, 1:6))))));

dlmwrite(fullfile(out, 'joint_trajectory.csv'), jointConfigArray, 'precision', '%.9g');
save('-text', fullfile(out, 'case_study.txt'), 'ctrlpoints', 'solution', 'nodes');

c1 = nMain == 2;
c2 = all([min(nDP), min(nG), min(nA), nInd] == nMain);
c3 = covered && all(err < 1e-6);
fprintf('[demo] C1 2 reconfigurations as in the authors'' video: %d; C2 all solvers agree: %d; C3 tracking: %d\n', c1, c2, c3);
verdict = {'FAIL', 'PASS'};
fprintf('[demo] RESULT: %s\n', verdict{1 + (c1 && c2 && c3)});

drawResult(out, ur5, env, all_44waypoints, jointConfigArray);
end

function [t, s] = timed(f, nodes)
% Median of 20 calls
t = zeros(1, 20);
for i = 1:20
    tic;
    s = f(nodes);
    t(i) = toc;
end
t = median(t);
end

function n = switches(s)
n = sum(diff(s(:, 2:end), 1, 2) ~= 0, 2);
end

function n = independentMinimum(vertices, tol)
% Shortest path over single IK solutions: a step costs 0 if every joint moves
% less than tol between consecutive waypoints, else 1. Uses no colours.
cost = zeros(size(vertices(1).gIK_, 1), 1);
for i = 2:numel(vertices)
    A = vertices(i-1).gIK_(:, 2:7);
    B = vertices(i).gIK_(:, 2:7);
    next = inf(size(B, 1), 1);
    for k = 1:size(B, 1)
        jump = max(abs(wrapToPi(A - B(k, :))), [], 2) >= tol;
        if ~isempty(jump), next(k) = min(cost + jump); end
    end
    cost = next;
end
n = min(cost);
end

function drawResult(out, robot, env, frames, traj)
close all;
rmpath(fullfile(fileparts(mfilename('fullpath')), 'headless'));
f = figure('visible', 'off');
P = zeros(size(traj, 1), 3);
for i = 1:size(traj, 1)
    P(i, :) = tform2trvec(getTransform(robot, traj(i, 1:6), 'tool0'));
end
views = [45 20; 135 10];
for v = 1:2
    subplot(1, 2, v);
    hold on;
    for i = 1:numel(env), show(env{i}); end
    for i = 1:size(frames, 3), visualiseAFrame(frames(:, :, i)); end
    colours = unique(traj(:, 7))';
    for c = colours
        switch c
            case -1, rgb = [0.6 0.6 0.6];
            case 1,  rgb = [0.2 0.7 0.2];
            case 2,  rgb = [0.2 0.2 0.7];
            case 6,  rgb = [0.7 0.2 0.2];
            case 7,  rgb = [0.2 0.7 0.7];
            otherwise, rgb = [0.8 0.6 0.1];
        end
        k = traj(:, 7) == c;
        plot3(P(k, 1), P(k, 2), P(k, 3), '.', 'Color', rgb, 'MarkerSize', 8);
    end
    clear show;                        % keep the robot of the other view
    show(robot, traj(end, 1:6));
    axis([-0.6 1 -0.8 0.8 -0.2 1.1]);
    view(views(v, 1), views(v, 2));
end
print(f, fullfile(out, 'case_study.png'), '-dpng', '-S1600,700');
end

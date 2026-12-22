function [T, vel, acc] = transformtraj(T0, TF, tInterval, t)
% Stand-in for transformtraj with its default linear time scaling: straight
% line in position, constant-speed rotation about a fixed axis (slerp).
% For a relative rotation of exactly 180 deg both turning directions are
% equally short and the toolbox's choice depends on rounding. TURN=-1 or +1
% in the environment picks the sign of the turn axis (main.m: about Y).
s = (t - tInterval(1)) / (tInterval(2) - tInterval(1));
R0 = T0(1:3, 1:3);
Rel = R0' * TF(1:3, 1:3);
ang = acos(max(-1, min(1, (trace(Rel) - 1)/2)));
if pi - ang < 1e-6
    [~, k] = max(diag(Rel));
    ax = (Rel(:, k) + [1:3 == k]')/2;
    ax = ax / norm(ax);
    turn = str2double(getenv('TURN'));
    if isnan(turn)
        turn = -1;
    end
    ax = turn * ax * sign(ax(k));
elseif ang < 1e-12
    ax = [0; 0; 1];
else
    ax = [Rel(3,2)-Rel(2,3); Rel(1,3)-Rel(3,1); Rel(2,1)-Rel(1,2)] / (2*sin(ang));
end
T = zeros(4, 4, numel(s));
for i = 1:numel(s)
    T(:, :, i) = axang2tform([ax', s(i)*ang]);
    T(1:3, 1:3, i) = R0 * T(1:3, 1:3, i);
    T(1:3, 4, i) = (1 - s(i))*T0(1:3, 4) + s(i)*TF(1:3, 4);
end
vel = [];
acc = [];
end

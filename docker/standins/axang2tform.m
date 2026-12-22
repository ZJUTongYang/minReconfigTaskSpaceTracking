function T = axang2tform(a)
% Rodrigues formula; the axis is normalised, as in the toolbox.
k = a(1:3) / norm(a(1:3));
K = [0 -k(3) k(2); k(3) 0 -k(1); -k(2) k(1) 0];
T = eye(4);
T(1:3, 1:3) = eye(3) + sin(a(4))*K + (1 - cos(a(4)))*(K*K);
end

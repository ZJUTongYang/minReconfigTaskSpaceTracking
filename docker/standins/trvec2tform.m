function T = trvec2tform(p)
T = eye(4);
T(1:3, 4) = p(:);
end

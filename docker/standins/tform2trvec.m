function p = tform2trvec(T)
p = reshape(T(1:3, 4, :), 3, [])';
end

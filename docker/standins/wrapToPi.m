function a = wrapToPi(a)
% Stand-in for the toolbox function: wrap to [-pi, pi], keeping +pi as +pi.
k = abs(a) > pi;
b = mod(a(k) + pi, 2*pi);
b(b == 0 & a(k) > 0) = 2*pi;
a(k) = b - pi;
end

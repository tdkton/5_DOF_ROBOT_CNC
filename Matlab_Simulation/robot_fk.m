function [p, pitch, Ts] = robot_fk(q, R)
%ROBOT_FK Dong hoc thuan robot 4 bac tu do - giong PC_Code/robot/kinematics.py.
%   [p, pitch, Ts] = robot_fk(q, R)
%   q     : 1x4 goc khop THUC (do) - 0 = vi tri home (encoder = 0)
%   R     : robot_data()
%   p     : 1x3 mui dao (mm) trong he the gioi THUC (da lat truc Y neu R.y_sign = -1)
%   pitch : goc nghieng truc spindle (do) so voi phuong ngang huong ra ngoai, -90 = chi thang xuong
%   Ts    : 4x4x6 he toa do T00..T04 va T0T (mui dao) (mm) trong he CAD / Simscape (chua lat Y)
if nargin < 2, R = robot_data(); end
qdh = R.direction(:)' .* q(:)' + R.home_offset;
th = qdh + R.dh.theta_off;
Ts = zeros(4, 4, 6);
Ts(:, :, 1) = eye(4);
for i = 1:4
    Ts(:, :, i + 1) = Ts(:, :, i) * dh_matrix(th(i), R.dh.d(i), R.dh.a(i), R.dh.alpha(i));
end
Ts(:, :, 6) = Ts(:, :, 5) * [eye(3) [0; 0; R.d_tool]; 0 0 0 1];   % he mui dao (co dinh voi khau 4)
T = Ts(:, :, 6);
pc = T(1:3, 4)';                                  % he CAD
t = T(1:3, 3)';                                   % huong truc spindle
x1 = [cosd(qdh(1)) sind(qdh(1)) 0];
rho = pc * x1';
s = sign(rho); if s == 0, s = 1; end
pitch = atan2d(t(3), s * (t * x1'));
p = pc .* [1 R.y_sign 1];
end

function A = dh_matrix(theta, d, a, alpha)
%DH classic: Rz(theta) Tz(d) Tx(a) Rx(alpha), goc do, chieu dai mm.
ct = cosd(theta); st = sind(theta); ca = cosd(alpha); sa = sind(alpha);
A = [ct -st*ca  st*sa a*ct
     st  ct*ca -ct*sa a*st
     0   sa     ca    d
     0   0      0     1];
end

function [q, all_q] = robot_ik(p, pitch, R, q_prev, use_soft)
%ROBOT_IK Dong hoc nghich dang dong robot 4 bac tu do - giong PC_Code/robot/kinematics.py.
%   [q, all_q] = robot_ik(p, pitch, R, q_prev, use_soft)
%   p        : 1x3 mui dao (mm), he the gioi THUC
%   pitch    : goc nghieng truc spindle (do), -90 = chi xuong
%   q_prev   : (tuy chon) 1x4 goc khop truoc do -> chon nghiem gan nhat
%   use_soft : (tuy chon, mac dinh true) chi nhan nghiem trong gioi han mem chong va cham
%   q        : 1x4 goc khop THUC (do) tot nhat, [] neu khong co nghiem hop le
%   all_q    : 4x4 ca 4 nghiem (vai truoc/sau x khuyu -1/+1), NaN neu ngoai tam voi
if nargin < 3 || isempty(R), R = robot_data(); end
if nargin < 4, q_prev = []; end
if nargin < 5, use_soft = true; end
d1 = R.dh.d(1); d2 = R.dh.d(2); dt = R.d_tool;
a1 = R.dh.a(1); a2 = R.dh.a(2); a3 = R.dh.a(3);
pc = p(:)' .* [1 R.y_sign 1];                     % he thuc -> he CAD
all_q = nan(4, 4);
k = 0;
for front = [true false]
    for elbow = [-1 1]
        k = k + 1;
        r2 = pc(1)^2 + pc(2)^2 - d2^2;
        if r2 < 0, continue, end
        rho = sqrt(r2) * (2 * front - 1);
        q1 = atan2d(pc(2), pc(1)) - atan2d(-d2, rho);
        s = sign(rho); if s == 0, s = 1; end
        psi = atan2d(sind(pitch), s * cosd(pitch));
        r = rho - a1 - dt * cosd(psi);            % tam khop J4 trong mat phang tay
        h = pc(3) - d1 - dt * sind(psi);
        D = (r^2 + h^2 - a2^2 - a3^2) / (2 * a2 * a3);
        if abs(D) > 1, continue, end
        q3 = atan2d(elbow * sqrt(1 - D^2), D);
        q2 = atan2d(h, r) - atan2d(a3 * sind(q3), a2 + a3 * cosd(q3));
        qdh = [q1 q2 q3 psi - q2 - q3];
        all_q(k, :) = wrap180(R.direction .* (qdh - R.home_offset));
    end
end
ok = all(isfinite(all_q), 2);
for k = 1:4
    if ok(k), ok(k) = within_limits(all_q(k, :), R, use_soft); end
end
cand = all_q(ok, :);
if isempty(cand), q = []; return, end
if isempty(q_prev)
    [~, i] = min(sum(cand.^2, 2));                % gan home nhat
else
    [~, i] = min(sum(wrap180(cand - q_prev(:)').^2, 2));
    cand(i, :) = q_prev(:)' + wrap180(cand(i, :) - q_prev(:)');   % lien tuc, khong nhay 360
end
q = cand(i, :);
end

function ok = within_limits(q, R, soft)
if soft
    ok = all(q >= R.soft_min - 1e-6) && all(q <= R.soft_max + 1e-6) && q(3) + q(4) >= R.q34_min - 1e-6;
else
    ok = all(q >= R.q_min - 1e-6) && all(q <= R.q_max + 1e-6);
end
end

function x = wrap180(x)
x = mod(x + 180, 360) - 180;
end

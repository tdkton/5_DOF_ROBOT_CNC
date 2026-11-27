function traj = make_trajectory(R, opt)
%MAKE_TRAJECTORY Quy dao mau cho mo phong: home -> diem dau -> phay duong tron -> ve home.
%   traj = make_trajectory(R, opt)
%   opt (tuy chon, struct):
%     center  [x y z] tam duong tron (mm, he the gioi thuc)   mac dinh [180 200 325]
%     radius  ban kinh (mm)                                   mac dinh 50
%     pitch   goc nghieng dung cu (do), -90 = chi xuong        mac dinh -90
%     T_move  thoi gian di chuyen home <-> diem dau (s)         mac dinh 2
%     T_path  thoi gian chay het duong tron (s)                 mac dinh 6
%     dt      buoc lay mau (s)                                  mac dinh 0.005
%   traj.t (Nx1, s), traj.q (Nx4, goc khop thuc, do), traj.p_ref (Nx3, mm, NaN ngoai doan phay)
if nargin < 1 || isempty(R), R = robot_data(); end
if nargin < 2, opt = struct(); end
def = struct('center', [180 200 325], 'radius', 50, 'pitch', -90, 'T_move', 2, 'T_path', 6, 'dt', 0.005);
f = fieldnames(def);
for k = 1:numel(f)
    if ~isfield(opt, f{k}), opt.(f{k}) = def.(f{k}); end
end

q_home = zeros(1, 4);
% --- doan phay: duong tron, van toc dang S (quintic) theo goc ---
tp = (0:opt.dt:opt.T_path)';
s = quintic(tp / opt.T_path) * 2 * pi;
P = opt.center + opt.radius * [cos(s) sin(s) zeros(size(s))];
Qp = zeros(numel(tp), 4);
q_prev = [];
for k = 1:numel(tp)
    q = robot_ik(P(k, :), opt.pitch, R, q_prev);
    if isempty(q)
        error('make_trajectory:unreachable', ...
              'Diem [%.1f %.1f %.1f] mm ngoai tam voi / gioi han mem - doi opt.center hoac opt.radius', ...
              P(k, 1), P(k, 2), P(k, 3));
    end
    Qp(k, :) = q;
    q_prev = q;
end
% --- home -> diem dau, diem cuoi -> home: noi suy quintic trong khong gian khop ---
tm = (0:opt.dt:opt.T_move)';
Q1 = q_home + quintic(tm / opt.T_move) .* (Qp(1, :) - q_home);
Q3 = Qp(end, :) + quintic(tm / opt.T_move) .* (q_home - Qp(end, :));
hold_n = round(0.5 / opt.dt);                      % dung 0.5 s giua cac doan

Q = [repmat(q_home, hold_n, 1); Q1; repmat(Qp(1, :), hold_n, 1); Qp;
     repmat(Qp(end, :), hold_n, 1); Q3; repmat(q_home, hold_n, 1)];
nanP = @(n) nan(n, 3);
Pref = [nanP(hold_n); nanP(numel(tm)); nanP(hold_n); P; nanP(hold_n); nanP(numel(tm)); nanP(hold_n)];
traj.t = (0:size(Q, 1) - 1)' * opt.dt;
traj.q = Q;
traj.p_ref = Pref;
traj.opt = opt;
end

function s = quintic(x)
%Noi suy bac 5: s(0)=0, s(1)=1, van toc va gia toc dau/cuoi = 0.
x = min(max(x, 0), 1);
s = 10 * x.^3 - 15 * x.^4 + 6 * x.^5;
end

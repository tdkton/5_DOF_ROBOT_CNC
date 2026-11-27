%RUN_SIMULATION Mo phong KIEM CHUNG DONG HOC robot 4 bac tu do bang Simscape Multibody.
%   Dung mo hinh (neu chua co), chay quy dao mau, mo Mechanics Explorer de xem robot 3D va kiem chung:
%     1. Mo hinh hinh hoc: vi tri + huong mui dung cu Simscape  ==  FK giai tich (robot_fk) tai goc khop do duoc
%     2. IK: FK(IK(p)) == p tren toan doan phay
%     3. Bam quy dao: goc khop do vs goc khop dat, mui dao vs duong phay dat
%   Doi quy dao: sua opt duoi day. Phan dong luc hoc (momen khop) tach rieng: run_dynamics.m
here = fileparts(mfilename('fullpath'));
addpath(here);
mdl = 'Robot4DOF';
if ~exist(fullfile(here, [mdl '.slx']), 'file')
    build_robot_model(mdl);
end

R = robot_data();
opt = struct('center', [180 200 325], 'radius', 50, 'pitch', -90, 'T_move', 2, 'T_path', 6);
traj = make_trajectory(R, opt);
q_ref = timeseries(traj.q, traj.t, 'Name', 'q_ref');
t_stop = traj.t(end);

load_system(fullfile(here, [mdl '.slx']));
out = sim(mdl);

% ------------------------------------------------------------ ket qua ----
ts = @(x) ts_matrix(x);                                                           % timeseries -> N x n
t = out.tip_xyz.Time;
q_meas = mod(R.direction .* (ts(out.q_dh_meas) - R.home_offset) + 180, 360) - 180;   % goc thuc (do)
tip = ts(out.tip_xyz) .* [1 R.y_sign 1];                                         % he CAD -> he thuc (mm)
Rm = ts(out.tool_R);                                                              % 9 phan tu / mau
zdir = Rm(:, 7:9) .* [1 R.y_sign 1];                                              % cot 3 = truc spindle

% 1. hinh hoc: Simscape vs FK giai tich tai CUNG goc khop
p_fk = zeros(numel(t), 3); z_fk = p_fk; p_cmd = p_fk;
q_cmd = interp1(traj.t, traj.q, t, 'linear', 'extrap');
for k = 1:numel(t)
    [p_fk(k, :), ~, Ts] = robot_fk(q_meas(k, :), R);
    z_fk(k, :) = Ts(1:3, 3, 6)' .* [1 R.y_sign 1];
    p_cmd(k, :) = robot_fk(q_cmd(k, :), R);
end
e_pos = vecnorm(tip - p_fk, 2, 2);
e_dir = acosd(min(1, abs(sum(zdir .* z_fk, 2))));
% 2. IK round-trip tren doan phay
ip = find(all(isfinite(traj.p_ref), 2));
e_ik = zeros(numel(ip), 1);
for k = 1:numel(ip)
    e_ik(k) = norm(robot_fk(traj.q(ip(k), :), R) - traj.p_ref(ip(k), :));
end
% 3. bam quy dao
e_q = max(abs(q_meas - q_cmd));
e_track = vecnorm(tip - p_cmd, 2, 2);

fprintf('\n===== KIEM CHUNG DONG HOC =====\n');
fprintf('1. Simscape vs FK (cung goc khop): vi tri lech max %.2e mm, huong truc dung cu lech max %.2e do\n', ...
        max(e_pos), max(e_dir));
fprintf('2. IK -> FK tren duong phay      : lech max %.2e mm\n', max(e_ik));
fprintf('3. Bam quy dao (do loc dau vao)  : goc khop lech max [%s] do, mui dao lech max %.3f mm\n', ...
        sprintf('%.3f ', e_q), max(e_track));
pitch_meas = asind(max(-1, min(1, zdir(:, 3))));                                 % goc nghieng truc dung cu
fprintf('   Goc nghieng dung cu tren doan phay: %.3f .. %.3f do (dat %.1f)\n', ...
        min(pitch_meas(t >= traj.t(ip(1)) & t <= traj.t(ip(end)))), ...
        max(pitch_meas(t >= traj.t(ip(1)) & t <= traj.t(ip(end)))), opt.pitch);

figure('Name', 'Robot4DOF - goc khop', 'Color', 'w');
plot(traj.t, traj.q, '--', 'LineWidth', 1); hold on; ax = gca; ax.ColorOrderIndex = 1;
plot(t, q_meas, 'LineWidth', 1.2); grid on;
xlabel('t (s)'); ylabel('goc khop thuc (do)'); title('Goc khop: dat (--) va do trong Simscape (-)');
legend(compose('q%d', 1:4), 'Location', 'best');

figure('Name', 'Robot4DOF - sai lech dong hoc', 'Color', 'w');
subplot(2, 1, 1); semilogy(t, max(e_pos, 1e-12), t, max(e_dir, 1e-12), 'LineWidth', 1.2); grid on;
ylabel('sai lech'); legend('vi tri (mm)', 'huong (do)'); title('Simscape vs FK giai tich (cung goc khop)');
subplot(2, 1, 2); plot(t, e_track, 'LineWidth', 1.2); grid on;
xlabel('t (s)'); ylabel('mm'); title('Mui dao do vs mui dao dat (tre do bo loc dau vao)');

figure('Name', 'Robot4DOF - mui dao', 'Color', 'w');
plot3(tip(:, 1), tip(:, 2), tip(:, 3), 'b', 'LineWidth', 1.2); hold on;
plot3(traj.p_ref(:, 1), traj.p_ref(:, 2), traj.p_ref(:, 3), 'r--', 'LineWidth', 1.5);
grid on; axis equal; xlabel('x (mm)'); ylabel('y (mm)'); zlabel('z (mm)');
legend('mui dao (Simscape)', 'duong phay dat', 'Location', 'best'); title('Quy dao mui dung cu (he the gioi thuc)');
view(35, 25);

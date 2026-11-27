%RUN_DYNAMICS (Tuy chon) Momen khop can thiet tren quy dao mau - phan DONG LUC HOC, tach khoi kiem chung dong hoc.
%   Khop o che do InputMotion + ComputedTorque: Simscape tinh momen de theo dung quy dao, ke ca trong luc.
%   Khoi luong lay tu robot_data.m (the tich mesh x khoi luong rieng - xem DENSITY trong export_from_python.py);
%   chua tinh dong co servo / hop so -> chi la uoc luong. Spindle (chay rieng) chi gop khoi luong vao khau 4.
here = fileparts(mfilename('fullpath'));
addpath(here);
mdl = 'Robot4DOF';
if ~exist(fullfile(here, [mdl '.slx']), 'file')
    build_robot_model(mdl);
end
R = robot_data();
traj = make_trajectory(R, struct('center', [180 200 325], 'radius', 50, 'pitch', -90, 'T_move', 2, 'T_path', 6));
q_ref = timeseries(traj.q, traj.t, 'Name', 'q_ref');
t_stop = traj.t(end);
load_system(fullfile(here, [mdl '.slx']));
out = sim(mdl);

t = out.tau.Time;
tau = ts_matrix(out.tau);
fprintf('Momen dinh |tau| (N*m):  J1 %.2f  J2 %.2f  J3 %.2f  J4 %.2f\n', max(abs(tau)));
figure('Name', 'Robot4DOF - momen khop', 'Color', 'w');
plot(t, tau, 'LineWidth', 1.2); grid on;
xlabel('t (s)'); ylabel('\tau (N\cdotm)'); title('Momen can thiet tai khop (ke ca trong luc)');
legend(compose('J%d', 1:4), 'Location', 'best');

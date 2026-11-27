%ROBOT_SETUP Nap tham so robot + quy dao mau vao base workspace cho mo hinh Robot4DOF.slx.
%   Duoc goi tu dong trong InitFcn cua mo hinh neu chua co bien q_ref, nen co the mo
%   Robot4DOF.slx roi bam Run ngay. Muon dung quy dao khac: tao traj (traj.t, traj.q do)
%   roi goi  q_ref = timeseries(traj.q, traj.t); t_stop = traj.t(end);
addpath(fileparts(mfilename('fullpath')));
R = robot_data();
traj = make_trajectory(R);
q_ref = timeseries(traj.q, traj.t, 'Name', 'q_ref');   % goc khop thuc (do)
t_stop = traj.t(end);
fprintf('robot_setup: quy dao %d diem, %.2f s\n', numel(traj.t), t_stop);

% robot_data.m - SINH TU DONG boi export_from_python.py tu PC_Code/config.ini
% + assets/cad_report.json. Dung sua tay: sua config.ini roi chay lai export_from_python.py.
% Don vi: chieu dai mm, goc do. khoi luong kg, quan tinh kg*m^2 (tai tam khoi, truc song song he khau).
% Robot 4 bac tu do (4 dong co q1..q4); spindle BS52 400 W - 48 VDC gan cung khau 4, chay rieng.
function R = robot_data()
% Bang DH classic: theta = q_DH(i) + theta_off(i), d, a, alpha (i = 1..4)
R.dh.d     = [283.59 -142.2 0 0];
R.dh.a     = [39.83 330.31 119.79 0];
R.dh.alpha = [90 0 0 90];
R.dh.theta_off = [0 0 0 90];
R.d_tool   = 250.1;   % he mui dao = T04 * Tz(d_tool), doc truc spindle (z4)
% Goc khop thuc q -> goc DH:  q_DH = direction .* q + home_offset
R.home_offset = [-90 90 -90 -90];
R.direction   = [1 1 1 1];
R.cad_pose_dh = [-97.7 -62.06 1.94 -15.6];   % goc DH cua tu the trong file lap rap
R.q_min = [-180 -180 -180 -180];   % gioi han khop thuc (do)
R.q_max = [180 180 180 180];
R.soft_min = [-170 -115 -35 -35];   % gioi han mem chong va cham (do)
R.soft_max = [170 108 175 175];
R.q34_min  = 0;   % rang buoc q3 + q4 >= q34_min (do)
R.z_min    = 0;   % mm
R.y_sign   = -1;   % -1: truc Y thuc te nguoc truc Y cua CAD / Simscape
R.step_file = 'D:/Desktop/ThuanMan_RobotCNC/CAD_Design/ROBOT_2.STEP';
% Part CAD: frame = chi so he DH chua part (0 = de co dinh, 1..4 = khau 1..4; spindle thuoc khau 4)
R.parts = struct([]);
R.parts(1).name = 'BASE'; R.parts(1).file = 'BASE.stl'; R.parts(1).frame = 0;
R.parts(1).color = [0.541176 0.560784 0.596078]; R.parts(1).opacity = 1; R.parts(1).mass = 2.8368;
R.parts(1).com = [0.0122527 -0.141794 128.826]; R.parts(1).inertia = [0.0137645 1.81259e-07 1.00819e-05; 1.81259e-07 0.00980673 -3.48478e-05; 1.00819e-05 -3.48478e-05 0.00878753];
R.parts(2).name = 'LINK1'; R.parts(2).file = 'LINK1.stl'; R.parts(2).frame = 1;
R.parts(2).color = [0.909804 0.639216 0.239216]; R.parts(2).opacity = 1; R.parts(2).mass = 2.17931;
R.parts(2).com = [-1.9901 -17.3224 -32.0827]; R.parts(2).inertia = [0.00731 -0.000311616 -4.06109e-06; -0.000311616 0.00627543 0.000365876; -4.06109e-06 0.000365876 0.00440817];
R.parts(3).name = 'LINK2'; R.parts(3).file = 'LINK2.stl'; R.parts(3).frame = 2;
R.parts(3).color = [0.247059 0.435294 0.847059]; R.parts(3).opacity = 1; R.parts(3).mass = 2.27844;
R.parts(3).com = [-135.095 0.0499019 59.2722]; R.parts(3).inertia = [0.00322295 2.90236e-05 0.00256094; 2.90236e-05 0.031488 -1.07684e-05; 0.00256094 -1.07684e-05 0.0301792];
R.parts(4).name = 'LINK3'; R.parts(4).file = 'LINK3.stl'; R.parts(4).frame = 3;
R.parts(4).color = [0.247059 0.643137 0.356863]; R.parts(4).opacity = 1; R.parts(4).mass = 0.961754;
R.parts(4).com = [-25.4929 -0.0401619 119.328]; R.parts(4).inertia = [0.00194082 3.16569e-07 -0.000328419; 3.16569e-07 0.00309933 1.87116e-06; -0.000328419 1.87116e-06 0.00173521];
R.parts(5).name = 'LINK4'; R.parts(5).file = 'LINK4.stl'; R.parts(5).frame = 4;
R.parts(5).color = [0.839216 0.270588 0.270588]; R.parts(5).opacity = 1; R.parts(5).mass = 0.160173;
R.parts(5).com = [0.00280643 64.7545 -0.00781899]; R.parts(5).inertia = [5.70084e-05 -5.74832e-09 -2.45117e-09; -5.74832e-09 0.000108052 2.45432e-08; -2.45117e-09 2.45432e-08 5.70008e-05];
R.parts(6).name = 'partlink4'; R.parts(6).file = 'partlink4.stl'; R.parts(6).frame = 4;
R.parts(6).color = [0.556863 0.356863 0.784314]; R.parts(6).opacity = 1; R.parts(6).mass = 1.23375;
R.parts(6).com = [0.185025 6.20765 96.858]; R.parts(6).inertia = [0.00679708 1.54389e-06 -1.44888e-06; 1.54389e-06 0.00649792 0.000757586; -1.44888e-06 0.000757586 0.00197648];
R.parts(7).name = 'HTNC 800W-1500W'; R.parts(7).file = 'HTNC_800W-1500W.stl'; R.parts(7).frame = 4;
R.parts(7).color = [0.909804 0.768627 0.239216]; R.parts(7).opacity = 1; R.parts(7).mass = 4.60566;
R.parts(7).com = [0.0137735 0.0695736 96.5409]; R.parts(7).inertia = [0.0167835 2.96896e-10 -5.49028e-07; 2.96896e-10 0.0167835 6.92897e-06; -5.49028e-07 6.92897e-06 0.00237187];
R.parts(8).name = 'bottom'; R.parts(8).file = 'bottom.stl'; R.parts(8).frame = 0;
R.parts(8).color = [0.356863 0.709804 0.784314]; R.parts(8).opacity = 0.35; R.parts(8).mass = 0;
R.parts(8).com = [0 0 0]; R.parts(8).inertia = [0 0 0; 0 0 0; 0 0 0];
end

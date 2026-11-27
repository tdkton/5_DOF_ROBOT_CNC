function build_robot_model(mdl)
%BUILD_ROBOT_MODEL Dung mo hinh Simscape Multibody Robot4DOF.slx tu robot_data.m + meshes/*.stl.
%   build_robot_model            -> tao / ghi de Robot4DOF.slx trong thu muc nay
%   Chay lai moi khi chay export_from_python.py (doi CAD / config.ini).
%
%   Robot 4 bac tu do (4 dong co) + spindle BS52 400 W - 48 VDC gan cung khau 4 (chay rieng, khong phai khop).
%   Cau truc (moi khau = 1 khop quay + 1 Rigid Transform theo hang DH):
%     World(=he 0) -> J1 -> DH1 -> he 1 -> ... -> J4 -> DH4 -> he 4 -> Tool (Tz d_tool) -> he mui dao
%     Revolute Joint i quay quanh truc z cua he i-1 mot goc q_DH(i);
%     DH i = Rz(theta_off) * Tz(d) * Tx(a) * Rx(alpha) (hang thu i bang DH).
%     Part CAD (File Solid, mesh da o he khau) gan thang vao he khau chua no.
%   Dieu khien: q_ref (goc khop thuc, do) -> q_DH = direction.*q + home_offset -> khop (InputMotion).
%   Xuat: q_dh_meas, tip_xyz, tool_R (kiem chung dong hoc - run_simulation.m);
%         tau = momen khop (ComputedTorque) chi dung cho phan dong luc hoc tuy chon run_dynamics.m.
if nargin < 1, mdl = 'Robot4DOF'; end
here = fileparts(mfilename('fullpath'));
addpath(here);
R = robot_data();
nj = numel(R.dh.d);

if bdIsLoaded(mdl), close_system(mdl, 0); end
slx = fullfile(here, [mdl '.slx']);
if exist(slx, 'file'), delete(slx); end
new_system(mdl);
load_system('sm_lib');
load_system('nesl_utility');
set_param(mdl, 'Solver', 'ode23t', 'RelTol', '1e-4', 'MaxStep', '0.01', 'StopTime', 't_stop', ...
          'ReturnWorkspaceOutputs', 'on', ...
          'InitFcn', sprintf('if ~exist(''q_ref'',''var''), run(''%s''); end', fullfile(here, 'robot_setup.m')));

add = @(lib, name, pos, varargin) add_block(lib, [mdl '/' name], 'Position', pos, varargin{:});
ph = @(name) get_param([mdl '/' name], 'PortHandles');
link = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');

% ---------------------------------------------------------- moi truong ----
add('sm_lib/Frames and Transforms/World Frame', 'World', [40 400 80 440]);
add('sm_lib/Utilities/Mechanism Configuration', 'Mechanism Configuration', [40 300 80 340], ...
    'UniformGravity', 'Constant', 'GravityVector', '[0 0 -9.80665]');
add('nesl_utility/Solver Configuration', 'Solver Configuration', [40 200 80 240]);
link(ph('Solver Configuration').RConn(1), ph('World').RConn(1));
link(ph('Mechanism Configuration').RConn(1), ph('World').RConn(1));

% ---------------------------------------------------------- tin hieu vao ----
x0 = 160; dx = 340;
xm = x0 + nj * dx + 200;                                 % cot Mux / To Workspace
add('simulink/Sources/From Workspace', 'q_ref', [40 40 120 70], ...
    'VariableName', 'q_ref', 'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value');
add('simulink/Math Operations/Gain', 'direction', [170 40 230 70], ...
    'Gain', mat2str(R.direction), 'Multiplication', 'Element-wise(K.*u)');
add('simulink/Math Operations/Bias', 'home_offset', [270 40 330 70], 'Bias', mat2str(R.home_offset));
add('simulink/Signal Routing/Demux', 'Demux', [380 20 385 90], 'Outputs', num2str(nj));
link(ph('q_ref').Outport(1), ph('direction').Inport(1));
link(ph('direction').Outport(1), ph('home_offset').Inport(1));
link(ph('home_offset').Outport(1), ph('Demux').Inport(1));
add('simulink/Signal Routing/Mux', 'Mux q', [xm 120 xm + 5 300], 'Inputs', num2str(nj));
add('simulink/Signal Routing/Mux', 'Mux tau', [xm 340 xm + 5 520], 'Inputs', num2str(nj));
add('simulink/Sinks/To Workspace', 'q_dh_meas', [xm + 60 195 xm + 160 225], 'VariableName', 'q_dh_meas', 'SaveFormat', 'Timeseries');
add('simulink/Sinks/To Workspace', 'tau', [xm + 60 415 xm + 160 445], 'VariableName', 'tau', 'SaveFormat', 'Timeseries');
link(ph('Mux q').Outport(1), ph('q_dh_meas').Inport(1));
link(ph('Mux tau').Outport(1), ph('tau').Inport(1));

% ------------------------------------------------- chuoi khop + khau ----
prev = ph('World').RConn(1);           % cong frame cua he i-1
frame_port = cell(1, nj + 1);
frame_port{1} = prev;
for i = 1:nj
    x = x0 + (i - 1) * dx;
    J = sprintf('J%d', i);
    add('sm_lib/Joints/Revolute Joint', J, [x 400 x + 60 460], ...
        'TorqueActuationMode', 'ComputedTorque', 'MotionActuationMode', 'InputMotion', ...
        'SensePosition', 'on', 'SenseTorqueForce', 'on');
    link(prev, ph(J).LConn(1));                                     % B = he i-1
    % q_DH(i) -> cong vao chuyen dong cua khop (loc bac 2 de co van toc / gia toc)
    sp = sprintf('S-PS q%d', i);
    add('nesl_utility/Simulink-PS Converter', sp, [x - 50 300 x - 20 330], 'Unit', 'deg', ...
        'FilteringAndDerivatives', 'filter', 'SimscapeFilterOrder', '2', 'InputFilterTimeConstant', '0.005');
    link(ph('Demux').Outport(i), ph(sp).Inport(1));
    link(ph(sp).RConn(1), ph(J).LConn(2));
    % cam bien: goc (RConn 2) + momen (RConn 3)
    pq = sprintf('PS-S q%d', i); pt = sprintf('PS-S tau%d', i);
    add('nesl_utility/PS-Simulink Converter', pq, [x + 100 330 x + 130 350], 'Unit', 'deg');
    add('nesl_utility/PS-Simulink Converter', pt, [x + 100 360 x + 130 380], 'Unit', 'N*m');
    link(ph(J).RConn(2), ph(pq).LConn(1));
    link(ph(J).RConn(3), ph(pt).LConn(1));
    link(ph(pq).Outport(1), ph('Mux q').Inport(i));
    link(ph(pt).Outport(1), ph('Mux tau').Inport(i));
    % hang DH i
    A = rotz(R.dh.theta_off(i)) * transl(0, 0, R.dh.d(i)) * transl(R.dh.a(i), 0, 0) * rotx(R.dh.alpha(i));
    A(abs(A) < 1e-12) = 0;
    D = sprintf('DH%d', i);
    add('sm_lib/Frames and Transforms/Rigid Transform', D, [x + 170 400 x + 230 460], ...
        'RotationMethod', 'RotationMatrix', 'RotationMatrix', mat2str(A(1:3, 1:3), 12), ...
        'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', mat2str(A(1:3, 4)', 12), ...
        'TranslationCartesianOffsetUnits', 'mm');
    link(ph(J).RConn(1), ph(D).LConn(1));
    prev = ph(D).RConn(1);
    frame_port{i + 1} = prev;
end

% ---------------------------------------------------------- part CAD ----
n_in_frame = zeros(1, nj + 1);
for k = 1:numel(R.parts)
    p = R.parts(k);
    f = p.frame;
    n_in_frame(f + 1) = n_in_frame(f + 1) + 1;
    x = x0 + (f - 1) * dx + 170;
    if f == 0, x = 40; end
    y = 520 + (n_in_frame(f + 1) - 1) * 90;
    name = matlab.lang.makeValidName(p.name);
    args = {'ExtGeomFileName', fullfile(here, 'meshes', p.file), 'UnitType', 'Custom', 'ExtGeomFileUnits', 'mm', ...
            'GraphicType', 'FromGeometry', 'GraphicVisPropType', 'SimpleVisualProperties', ...
            'GraphicDiffuseColor', mat2str(p.color, 4), 'GraphicOpacity', num2str(p.opacity)};
    if p.mass > 0
        I = p.inertia;
        args = [args, {'InertiaType', 'Custom', 'Mass', num2str(p.mass, 8), ...
                'CenterOfMass', mat2str(p.com, 8), 'CenterOfMassUnits', 'mm', ...
                'MomentsOfInertia', mat2str(diag(I)', 8), ...
                'ProductsOfInertia', mat2str([I(2, 3) I(3, 1) I(1, 2)], 8)}];      %#ok<AGROW>
    else
        args = [args, {'InertiaType', 'PointMass', 'Mass', '1e-3'}];             %#ok<AGROW>
    end
    add('sm_lib/Body Elements/File Solid', name, [x y x + 60 y + 60], args{:});
    link(frame_port{f + 1}, ph(name).RConn(1));
end

% ------------------------------------- he mui dao (co dinh voi khau 4) ----
xt = x0 + nj * dx;
add('sm_lib/Frames and Transforms/Rigid Transform', 'Tool', [xt 400 xt + 60 460], ...
    'RotationMethod', 'None', 'TranslationMethod', 'Cartesian', ...
    'TranslationCartesianOffset', mat2str([0 0 R.d_tool], 12), 'TranslationCartesianOffsetUnits', 'mm');
link(frame_port{nj + 1}, ph('Tool').LConn(1));
tool = ph('Tool').RConn(1);
add('sm_lib/Frames and Transforms/Transform Sensor', 'Tip sensor', [xt + 100 520 xt + 160 580], ...
    'MeasurementFrame', 'World', 'SenseXYZ', 'on');
link(ph('World').RConn(1), ph('Tip sensor').LConn(1));
link(tool, ph('Tip sensor').RConn(1));
add('nesl_utility/PS-Simulink Converter', 'PS-S tip', [xt + 210 540 xt + 240 560], 'Unit', 'mm');
link(ph('Tip sensor').RConn(2), ph('PS-S tip').LConn(1));
add('simulink/Sinks/To Workspace', 'tip_xyz', [xt + 280 535 xt + 380 565], ...
    'VariableName', 'tip_xyz', 'SaveFormat', 'Timeseries');
link(ph('PS-S tip').Outport(1), ph('tip_xyz').Inport(1));
% huong he mui dao (ma tran quay, cot 3 = truc spindle) - kiem chung dong hoc huong
add('sm_lib/Frames and Transforms/Transform Sensor', 'Tool R sensor', [xt + 100 620 xt + 160 680], ...
    'MeasurementFrame', 'World', 'SenseR', 'on');
link(ph('World').RConn(1), ph('Tool R sensor').LConn(1));
link(tool, ph('Tool R sensor').RConn(1));
add('nesl_utility/PS-Simulink Converter', 'PS-S R', [xt + 210 640 xt + 240 660]);
link(ph('Tool R sensor').RConn(2), ph('PS-S R').LConn(1));
add('simulink/Sinks/To Workspace', 'tool_R', [xt + 280 635 xt + 380 665], ...
    'VariableName', 'tool_R', 'SaveFormat', 'Timeseries');
link(ph('PS-S R').Outport(1), ph('tool_R').Inport(1));

set_param(mdl, 'Description', ['Robot 4 bac tu do (J1 de, J2 vai, J3 khuyu, J4 co tay) + spindle BS52 400 W - 48 VDC ' ...
    'gan cung khau 4, chay rieng. Sinh boi build_robot_model.m - chay run_simulation.m de kiem chung dong hoc.']);
save_system(mdl, slx);
fprintf('Da tao %s\n', slx);
end

function T = rotz(a)
T = [cosd(a) -sind(a) 0 0; sind(a) cosd(a) 0 0; 0 0 1 0; 0 0 0 1];
end

function T = rotx(a)
T = [1 0 0 0; 0 cosd(a) -sind(a) 0; 0 sind(a) cosd(a) 0; 0 0 0 1];
end

function T = transl(x, y, z)
T = eye(4); T(1:3, 4) = [x; y; z];
end

function p = legFK_body(q, legID, L1, L2, L3, body_length, link_radius)
% legFK_body  单条腿正运动学（body frame）
%
% 输入：
%   q = [q1;q2;q3]   三个关节角
%   legID            1=LF,2=RF,3=LR,4=RR
%   L1,L2,L3         三段杆长
%   body_length      机体长度
%
% 输出：
%   p = [x;y;z]      足端在 body frame 坐标

%% 关节角
q1 = q(1);
q2 = q(2);
q3 = q(3);

%% hip offset
half = 0.5 * body_length;

switch legID
    case 1 % LF
        hip_off = [ +half; +half; 0 ];
    case 2 % RF
        hip_off = [ +half; -half; 0 ];
    case 3 % LR
        hip_off = [ -half; +half; 0 ];
    case 4 % RR
        hip_off = [ -half; -half; 0 ];
    otherwise
        error('legID must be 1..4');
end

%% -------- 1. 平面2R机构 --------

% 从 hip-pitch 关节开始
x_eff = L2*cos(q2) + L3*cos(q2+q3);
z     = -L2*sin(q2) - L3*sin(q2+q3);

%% -------- 2. 加上 L1 偏移 --------
x_plane = x_eff + L1;
y_plane = 0;

%% -------- 3. yaw 旋转回 body frame --------
x = cos(q1)*x_plane - sin(q1)*y_plane;
y = sin(q1)*x_plane + cos(q1)*y_plane;

%% -------- 4. 加上底端的圆球半径 --------
z = z - link_radius;

%% -------- 5. 加 hip offset --------
p = hip_off + [x; y; z];

end
function [pos_ref, rpy_ref] = body_pose_planner(pos_last, rpy_last, v_cmd, w_cmd, body_height, link_radius, dt)

% state = [x;y;z;roll;pitch;yaw]
% dt为采样时间

x_last = pos_last(1);
y_last = pos_last(2);
yaw_last = rpy_last(3);

%% 速度指令
v = v_cmd;
w = w_cmd;

%% 平面运动更新
x = x_last + v*cos(yaw_last)*dt; 
y = y_last + v*sin(yaw_last)*dt;
yaw = yaw_last + w*dt;

%% 地形高度 -> 机身高度的提高
% 用一个斜坡来拟合整个楼梯
z_terrain = 0;

if x <= 1.0
    z_terrain = 0;

elseif x > 1.0 && x <= 2.0
    % 楼梯平均坡度: 0.08 / 0.2 = 0.4
    z_terrain = 0.4 * (x - 1.0);

elseif x > 2.0 && x <= 4.5
    % 过了2.0之后保持最高点
    z_terrain = 0.4;

elseif x > 4.5 && x <= 6.0
    % 楼梯平均坡度: 0.08 / 0.3 = 4/15
    z_terrain = 0.4 - 4/15 * (x - 4.5);

elseif x > 6.0
    z_terrain = 0;

end

%% 地形坡度 -> pitch
if x <= 1.0
    pitch = 0;

elseif x > 1.0 && x < 1.2
    t = (x - 1.0) / (1.2 - 1.0);
    t = t*t*(3 - 2*t);   % smoothstep
    pitch = deg2rad(-18 * t); % 从0 → -18

elseif x >= 1.2 && x <= 2.0
    pitch = deg2rad(-18);

elseif x > 2.0 && x < 2.4
    t = (x - 2.0) / (2.4 - 2.0);
    t = t*t*(3 - 2*t);   % smoothstep
    pitch = deg2rad(-18 * (1 - t));   % 从-18 → 0

elseif x >= 2.4 && x <= 4.2
    pitch = 0;

elseif x > 4.2 && x < 4.5
    t = (x - 4.2) / (4.5 - 4.2);
    t = t*t*(3 - 2*t);   % smoothstep
    pitch = deg2rad(12 * t);   % 从0 → 12

elseif x >= 4.5 && x <= 5.7
    pitch = deg2rad(12);

elseif x > 5.7 && x < 6.0
    t = (x - 5.7) / (6.0 - 5.7);
    t = t*t*(3 - 2*t);   % smoothstep
    pitch = deg2rad(12 * (1 - t));   % 从12 → 0

else
    pitch = 0;

end

%% 身体高度
% 上楼梯时，适度压低重心，防止后腿被拉断

% 初始值
crouch_margin = 0;

if pitch <= 0 % 往上踏步
    crouch_margin = abs(pitch) * 0.20; 

elseif pitch > 0 % 往下踏步
    crouch_margin = abs(pitch) * 0.20; 

end

z = z_terrain + (body_height - crouch_margin) + link_radius;

%% roll 简化为0
roll = 0;

%% 更新状态
pos_ref = [x;y;z];
rpy_ref = [yaw;pitch;roll];

end
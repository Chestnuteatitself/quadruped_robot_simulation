function [q, valid] = legIK_body(p, legID, L1, L2, L3, body_length, link_radius, knee_up)
% legIK_body  单腿逆运动学（Body Frame）
%
% 输入:
%   p            [px, py, pz] 足端在机体坐标系中的位置 (m)
%   legID        腿编号: 1=LF, 2=RF, 3=LR, 4=RR
%   L1, L2, L3   三段连杆长度
%   body_length  机体长度 (用于 hip offset)
%   knee_up      膝关节构型选择
%                  1 = 膝盖向上
%                  0 = 膝盖向下
%
% 输出:
%   q            [q1; q2; q3] 三个关节角 (rad)
%   valid        是否有解 (1=有效, 0=不可达)
%
% 坐标与建模约定:
%   Body Frame: x 前, y 左, z 上
%
%   Hip 位置:
%       LF  (+L/2, +L/2, 0)
%       RF  (+L/2, -L/2, 0)
%       LR  (-L/2, +L/2, 0)
%       RR  (-L/2, -L/2, 0)
%
%   关节定义:
%       q1 : hip yaw
%       q2 : hip pitch
%       q3 : knee pitch
%
%   求解流程:
%       1. Body → Hip 坐标
%       2. 求 q1 (yaw)
%       3. 旋转到 sagittal plane
%       4. 去除 L1 偏移
%       5. 平面 2R 逆运动学求解 q2 q3


%% 初始化
q     = [NaN; NaN; NaN];
valid = 0;


%% 1. 计算 Hip Offset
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
        error('legID must be 1..4 (LF,RF,LR,RR)');
end


%% 2. 目标点转换到 Hip 坐标系
p_rel = p - hip_off;

x = p_rel(1);
y = p_rel(2);
z = p_rel(3);    % z: upward positive
z = z + link_radius;

%% 3. 计算 Hip Yaw (q1)
q1 = atan2(y, x);


%% 4. 旋转到 Sagittal Plane
% R(-q1) * [x;y]
x_plane =  cos(q1)*x + sin(q1)*y;
y_plane = -sin(q1)*x + cos(q1)*y;   % 理论上 ≈ 0


%% 5. 去除 L1 偏移 (yaw 轴 → hip-pitch 轴)
x_eff = x_plane - L1;


%% 6. 平面距离
s = sqrt(x_eff^2 + z^2);


%% 7. 可达性检查
eps_tol = 1e-9;

cos_q3   = (L2^2 + L3^2 - s^2) / (2*L2*L3);
cos_beta = (L2^2 + s^2 - L3^2) / (2*L2*s);

if isnan(s) || s < eps_tol || abs(cos_q3) > 1+1e-6 || any(isnan([cos_q3, cos_beta]))
    q = [NaN; NaN; NaN];
    valid = 0;
    return;
end

% 数值安全限制
cos_q3   = max(min(cos_q3,1),-1);
cos_beta = max(min(cos_beta,1),-1);


%% 8. 平面 2R 逆运动学
alpha = atan2(-z, x_eff);
beta  = acos(cos_beta);

if knee_up == 1
    % 膝盖向上
    q2 = alpha - beta;
    q3 = pi - acos(cos_q3);

elseif knee_up == 0
    % 膝盖向下
    q2 = alpha + beta;
    q3 = -acos(cos_q3);

else
    error('knee_up must be 0 or 1');
end


%% 9. 输出
q     = [q1; q2; q3];
valid = 1;

end
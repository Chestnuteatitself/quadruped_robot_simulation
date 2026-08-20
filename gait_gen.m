function [phi_LF, stance_LF, ...
          phi_RF, stance_RF, ...
          phi_LR, stance_LR, ...
          phi_RR, stance_RR] = ... 
          gait_gen(t, gait_mode, P, b, r)
% ----------------------------------------------------
% 输入:
%   t         当前时间
%   gait_type 步态类型: 1-Trot  2-Bound  3-Pace  4-Pronk 5-Walk
%   P         步态周期 (秒)
%   r         触地比例 (0~1)
%   b         偏移比例(0~1)，常用0.5
%
% 输出:
%   phi_*     相位 ∈ [0,1)
%   stance_*  触地标志（1=触地，0=摆动）
% ----------------------------------------------------

% ---- 基础相位（0~1） -------------------------------
phi = mod(t / P, 1); % 用 mod 函数来让 φ 始终在[0,1)内循环

% ---- 设置偏移（相位差） ----------------------------
switch gait_mode
    
    case 1  % Trot 对角步态
        o_LF = 0;   o_RR = 0;
        o_RF = b;   o_LR = b;

    case 2  % Bound 跃进步态（前腿同步、后腿同步）
        o_LF = 0;   o_RF = 0;
        o_LR = b;   o_RR = b;

    case 3  % Pace 踱步步态（同侧同步）
        o_LF = 0;   o_LR = 0;
        o_RF = b;   o_RR = b;

    case 4  % Pronk 弹跳步态（全部同步）
        o_LF = 0;   o_RF = 0;
        o_LR = 0;   o_RR = 0;

    case 5  % 爬行步态（抬脚顺序 LF -> RH -> RF -> LH）
        % 此处是落脚顺序
        phi_lift_LF = 0.00;
        phi_lift_RR = 0.25;
        phi_lift_RF = 0.50;
        phi_lift_LR = 0.75;
    
        % 此处转换为抬脚顺序
        o_LF = mod(r - phi_lift_LF, 1);
        o_RR = mod(r - phi_lift_RR, 1);
        o_RF = mod(r - phi_lift_RF, 1);
        o_LR = mod(r - phi_lift_LR, 1);

    otherwise   % 默认 trot
        o_LF = 0;   o_RR = 0;
        o_RF = b;   o_LR = b;
end

% ---- 计算相位 φ ------------------------------------
phi_LF = mod(phi + o_LF, 1);
phi_RF = mod(phi + o_RF, 1);
phi_LR = mod(phi + o_LR, 1);
phi_RR = mod(phi + o_RR, 1);

% ---- 根据相位 φ 进一步判断 stance  -----------------------------------
stance_LF = double(phi_LF < r);
stance_RF = double(phi_RF < r);
stance_LR = double(phi_LR < r);
stance_RR = double(phi_RR < r);

end

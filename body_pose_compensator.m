function [pos_cmd, rpy_cmd, pos_filt_new, rpy_filt_new] = body_pose_compensator(...
    pos_ref, rpy_ref, ...
    pos_cur_raw, rpy_cur_raw, ...
    pos_filt_last, rpy_filt_last, ...
    t, dt, gait_period, gait_r)

% --- 默认值 ---
pos_cmd = pos_ref;
rpy_cmd = rpy_ref;
pos_filt_new = pos_filt_last;
rpy_filt_new = rpy_filt_last;

%% 1. 传感器预处理：一阶低通滤波
alpha = 0.1; 
pos_filt_new = (1 - alpha) * pos_filt_last + alpha * pos_cur_raw;
rpy_filt_new = (1 - alpha) * rpy_filt_last + alpha * rpy_cur_raw;

%% 2. 爬行步态静态重心偏移
phi = mod(t / gait_period, 1);

max_shift_x = 0.028; 
max_shift_y = 0.035;

% 预设四个稳定目标点 (加一个末尾点闭环)
% 顺序对应 LF, RR, RF, LR 抬腿时需要的重心位置
P_x = [-max_shift_x,  max_shift_x, -max_shift_x,  max_shift_x, -max_shift_x];
P_y = [-max_shift_y,  max_shift_y,  max_shift_y, -max_shift_y, -max_shift_y];

% 计算当前处于哪一个 0.25 的小周期 (1=LF, 2=RR, 3=RF, 4=LR)
phase_idx = floor(phi / 0.25) + 1;
local_phi = mod(phi, 0.25); % 小周期内的局部进度 0~0.25

% 根据设定的触地系数动态计算时间分配
swing_time = 1 - gait_r;             % 比如 1 - 0.85 = 0.15 (摆动时间)
transition_time = 0.25 - swing_time; % 比如 0.25 - 0.15 = 0.10 (重心转移时间)

if local_phi <= swing_time
    % 阶段 A：单腿正在空中摆动，重心固定在当前目标点，维持三角形稳定
    t_interp = 0;
else
    % 阶段 B：该腿已落地，当前是四足全支撑。
    % 利用这段时间将重心平滑移动到下一个目标点，为下一条腿抬起做准备
    t_raw = (local_phi - swing_time) / transition_time;
    % 使用 Smoothstep 三阶平滑公式，保证速度和加速度连续 (两端导数为0)
    t_interp = t_raw * t_raw * (3 - 2 * t_raw); 
end

% 计算插值后的偏移量
shift_x = P_x(phase_idx) + t_interp * (P_x(phase_idx+1) - P_x(phase_idx));
shift_y = P_y(phase_idx) + t_interp * (P_y(phase_idx+1) - P_y(phase_idx));

% 将动态偏移量叠加到参考路径上
pos_ref_shifted = pos_ref + [shift_x; shift_y; 0];

if t >= 0.75
    %% 3. 计算误差与角度标准化 (基于平滑漂移后的参考位置)
    error_pos = pos_ref_shifted - pos_filt_new;
    error_rpy = rpy_ref - rpy_filt_new;
    error_rpy = atan2(sin(error_rpy), cos(error_rpy)); 
    
    %% 4. 分配权重
    Kp_pos = [0.2; 0.7; 0.15]; 
    Kp_rpy = [3.0; 1.5; 1.5]; 
    
    %% 5. 计算补偿增量
    pos_delta = Kp_pos .* error_pos;
    rpy_delta = Kp_rpy .* error_rpy;
    
    %% 6. 安全限幅
    max_p_comp = 0.06; 
    pos_delta = max(min(pos_delta, max_p_comp), -max_p_comp);
    max_r_comp = 10 * (pi/180); 
    rpy_delta = max(min(rpy_delta, max_r_comp), -max_r_comp);
    
    %% 7. 输出最终指令
    pos_cmd = pos_ref_shifted + pos_delta;
    rpy_cmd = rpy_ref + rpy_delta;
end
end
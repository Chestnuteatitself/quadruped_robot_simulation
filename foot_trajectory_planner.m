function [p_foot_body, ...
          p_start_world_out, p_mid_world_out, p_target_world_out] = ...
          foot_trajectory_planner( ...
          phi, ...
          p_foot_world_cur, ...
          pos_body_cmd, rpy_body_cmd, ...
          stance, stance_last, ...
          step_height, ...
          p_start_world_last, p_mid_world_last, p_target_world_last, ...
          r, ...
          p_hip_world, v_world_cur, v_cmd, T_stance, k_v, ...
          stance_offset_body)
%% ===============================
% 1. 默认 = 上一时刻世界坐标
p_start_world  = p_start_world_last;
p_mid_world    = p_mid_world_last;
p_target_world = p_target_world_last;

% 闭环补偿系数 (0 ~ 1)，决定一步吃掉多少误差
k_pos_comp = 0.5; 

%% ===============================
% 2. 相位切换时更新落脚点
if stance ~= stance_last
    
    if stance == 0 % 进入摆动相
 
        % 【修正：保证轨迹连续性】
        % 摆动相起点使用上一次的期望落点，绝对不强行掰到实际位置，防止抬腿瞬间力矩突变抖动
        p_start_world = p_target_world_last;
        
        % 【计算此刻的实际累计误差】
        % 误差 = 理想落点(本来该在的地方) - 真实足端(实际滑移或形变后在的地方)
        pos_error = p_target_world_last - p_foot_world_cur;

        % ====== 安全限幅，防止误差滚雪球导致跨步过大 ======
        max_error_comp = 0.03; % 最大只允许补偿 3 厘米
        pos_error = max(min(pos_error, max_error_comp), -max_error_comp);
        
        %% =========== 爬行式机器人-Raibert 启发式落脚点 ===========
        % 1. 提取当前期望偏航角 yaw
        yaw_cmd = rpy_body_cmd(1);
        
        % 2. 将标量期望速度 v_cmd 投影到世界坐标系
        v_hip_cmd_x = v_cmd * cos(yaw_cmd);
        v_hip_cmd_y = v_cmd * sin(yaw_cmd);
        
        % 3. 计算 Raibert 偏移
        offset_x = (v_hip_cmd_x * T_stance / 2) + k_v * (v_world_cur(1) - v_hip_cmd_x);
        offset_x = max(min(offset_x, 0.06), -0.06); % 安全限幅
        offset_y = 0; % 爬行步态横向默认不加 Raibert
        
        % 4. 爬行式机器人的自然站立偏置
        dx_world = stance_offset_body(1) * cos(yaw_cmd) - stance_offset_body(2) * sin(yaw_cmd);
        dy_world = stance_offset_body(1) * sin(yaw_cmd) + stance_offset_body(2) * cos(yaw_cmd);
        
        % 5. 目标落脚点 = 髋关节投影 + 自然偏置 + Raibert 偏移 + 【目标落点误差补偿】
        p_target_world = p_hip_world + ...
                         [dx_world + offset_x; dy_world + offset_y; 0] + ...
                         k_pos_comp * [pos_error(1); pos_error(2); 0];
        %% =======================================================
        
        % 6. Z 轴地形高度从函数中获取
        p_target_world(3) = terrain_height(p_target_world(1), p_target_world(2));
        
        %% =====基于 X 轴的边缘前探与防踩空逻辑==================== 
        probe_dist = 0.04;  % 前探距离 (X轴正向)
        pull_dist  = 0.04;  % 踩空时的回拉距离 (X轴负向)
        
        % 只在 X 轴往前加 0.04 进行前探测试
        probe_x = p_target_world(1) + probe_dist;
        z_probe = terrain_height(probe_x, p_target_world(2));
        
        % 判断：如果前探点高度比当前落地点低 0.03 以上，说明前方是边缘
        if p_target_world(3) - z_probe > 0.03
            % 落脚点在 X 轴上往回拉 0.02
            p_target_world(1) = p_target_world(1) - pull_dist;
            
            % 坐标改变后，必须刷新落脚点真实的 Z 轴高度
            p_target_world(3) = terrain_height(p_target_world(1), p_target_world(2));
        end
        %% ========================================================

        % 要踏上台阶时
        if p_target_world(3) - p_start_world(3) > 0.03
            p_target_world(1) = p_target_world(1) + 0.05;
            p_mid_world = 0.8 * p_start_world + 0.2 * p_target_world;

        % 要下台阶时    
        elseif p_start_world(3) - p_target_world(3) > 0.03
            p_target_world(1) = p_target_world(1) + 0.05;
            p_mid_world = 0.2 * p_start_world + 0.8 * p_target_world;
            
        % 正常情况    
        else
            p_mid_world = (p_start_world + p_target_world)/2;
        end
        p_mid_world(3) = max(p_start_world(3), p_target_world(3)) + step_height;
        
    else % 进入支撑相
        
        p_start_world  = p_target_world_last;
        p_mid_world    = p_target_world_last;
        p_target_world = p_target_world_last;
        
    end
end

%% ===============================
% 3. 世界 -> 机体坐标转换
R = eul2rotm(rpy_body_cmd', 'ZYX');
p_start_body  = R' * (p_start_world  - pos_body_cmd);
p_mid_body    = R' * (p_mid_world    - pos_body_cmd);
p_target_body = R' * (p_target_world - pos_body_cmd);

%% ===============================
% 4. 支撑相：直接确定为上一次的target，不插值
if stance == 1
    p_foot_body = p_target_body;
else    
    %% ===============================
    % 5. 摆动相：Bezier 插值  
    s = (phi - r) / (1-r);
    s = min(max(s,0),1);
    
    % 防止端点跳变
    if s <= 1e-6
        p_foot_body = p_start_body;
    elseif s >= 1-1e-6
        p_foot_body = p_target_body;
    else
        p_foot_body = (1-s).^2 .* p_start_body + ...
                      2*(1-s).*s .* p_mid_body + ...
                      s.^2 .* p_target_body;
    end
end

%% ===============================
% 6. 输出给 Unit Delay
p_start_world_out  = p_start_world;
p_mid_world_out    = p_mid_world;
p_target_world_out = p_target_world;
end
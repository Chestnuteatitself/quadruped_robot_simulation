function [p_LF, p_RF, p_LR, p_RR] = get_hip_projections(pos_cmd, rpy_cmd, body_length)
    % 输入说明：
    % pos_cur: [x, y, z] 质心位置
    % rpy_cur: [yaw, pitch, roll] 弧度制，需符合 ZYX 顺序
    % body_length: 机身正方形边长
    
    % 1. 计算旋转矩阵 (直接调用内置函数)
    % eul2rotm 要求输入为行向量 [yaw, pitch, roll]
    R = eul2rotm(rpy_cmd(:)', 'ZYX');
    
    % 2. 定义机身系下的髋关节坐标
    L = body_length / 2;
    % 顺序：LF(左前), RF(右前), LR(左后), RR(右后)
    hip_body = [ L,  L, -L, -L;  % x: 前
                 L, -L,  L, -L;  % y: 左
                 0,  0,  0,  0]; % z
    
    % 3. 变换到世界坐标系
    % pos_cur(:) 确保是列向量，R * hip_body 是 3x4 矩阵
    hip_world = pos_cmd(:) + R * hip_body;
    
    % 4. 提取并强制投影到地面 (Z=0)
    p_LF = [hip_world(1, 1); hip_world(2, 1); hip_world(3, 1)];
    p_RF = [hip_world(1, 2); hip_world(2, 2); 0];
    p_LR = [hip_world(1, 3); hip_world(2, 3); 0];
    p_RR = [hip_world(1, 4); hip_world(2, 4); 0];
end
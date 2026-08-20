function p_world = p_bodytoWorld(p_leg, body_position, body_rpy)
    % 输入：
    % p_body: 足端在机身坐标系下的坐标 [x; y; z]
    % body_position: 机身在世界坐标系下的位置 [X; Y; Z]
    % body_rpy: 机身姿态角 [roll; pitch; yaw] (弧度)

    % 将 [roll; pitch; yaw] 翻转为 [yaw; pitch; roll] 以匹配 'ZYX' 顺序
    R = eul2rotm(flip(body_rpy'), 'ZYX');

    % 坐标转换公式
    p_world = R * p_leg + body_position;
end
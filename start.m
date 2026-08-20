clear;

%% ---- 仿真参数 ------------------
sample_time = 0.001;
floor_color = [0.65 0.60 0.72]; % 柔和莫兰迪紫

%% ---- 数学参数 ------------------
pi = 3.14; % 定义了π

%% ---- 机身参数 ------------------
% 如下为机身的尺寸参数
body_length = 0.25; % 身体的长与宽
body_thickness = 0.13; % 身体的厚度（上板顶面和下板底面距离）

% 如下为物理与外观参数
body_density = 2700; % 身体的密度（kg/m^3）
body_color = [0.55 0.68 0.55]; % 柔和莫兰迪绿

%% ---- 连杆圆柱参数 ------------------
link1_length = 0.08; % 连杆1长度
link2_length = 0.16; % 连杆2长度
link3_length = 0.16; % 连杆3长度
link_radius = 0.012; % 足端橡胶球半径
link_density = 2700; % 腿的密度（kg/m^3）
link_color = [0.55 0.68 0.55]; % 柔和莫兰迪绿

%% ---- 机身规划参数 --------------
v_body_cmd = 0.05;

%% ---- 步态参数 ------------------
gait_period = 3; % 步态周期
gait_bias = 0.5; % 步态偏移比例
gait_r = 0.88; % 触地系数

%% ---- 落脚点参数 ----------------
step_height = 0.1;
h_desire = 0.17;
kv_raibert = 0.02; % Raibert启发式落脚点参数

% Raibert自然站立位在x、y坐标下的偏置
p_stance_offset_LF = [0.095; 0.215];
p_stance_offset_RF = [0.095; -0.215];
p_stance_offset_LR = [-0.095; 0.215];
p_stance_offset_RR = [-0.095; -0.215];

% 以下都是基于世界系的
% LF初始摆动相
p_LF_init = [0.22; 0.34; 0];

% RF初始支撑相
p_RF_init = [0.22; -0.34; 0];

% LR初始支撑相
p_LR_init = [-0.22; 0.34; 0];

% RR初始支撑相
p_RR_init = [-0.22; -0.34; 0];

%% ---- 接触力参数 ------------------
stiffness = 1e5; % 刚度 (N/m)
damping = 1e3; % 阻尼 (N/(m/s))
transition_region_width = 1e-4; % 过渡区 (m)

static_friction = 0.7; % 静摩擦
dynamic_friction = 0.5; % 动摩擦

%% ---- 关节角度（°）参数 ------------------
% swing joint
swing_joint1_init_angle = 45;
swing_joint1_max_angle = 135;
swing_joint1_min_angle = -45;

swing_joint2_init_angle = -45;
swing_joint2_max_angle = 45;
swing_joint2_min_angle = -135;

swing_joint3_init_angle = 135;
swing_joint3_max_angle = 225;
swing_joint3_min_angle = 45;

swing_joint4_init_angle = -135;
swing_joint4_max_angle = -45;
swing_joint4_min_angle = -225;

% hip joint
hip_joint1_init_angle = 30;
hip_joint1_max_angle = 90;
hip_joint1_min_angle = -45;

hip_joint2_init_angle = 30;
hip_joint2_max_angle = 90;
hip_joint2_min_angle = -45;

hip_joint3_init_angle = 30;
hip_joint3_max_angle = 90;
hip_joint3_min_angle = -45;

hip_joint4_init_angle = 30;
hip_joint4_max_angle = 90;
hip_joint4_min_angle = -45;

% knee joint
knee_joint1_init_angle = 60;
knee_joint1_max_angle = 135;
knee_joint1_min_angle = -45;

knee_joint2_init_angle = 60;
knee_joint2_max_angle = 135;
knee_joint2_min_angle = -45;

knee_joint3_init_angle = 60;
knee_joint3_max_angle = 135;
knee_joint3_min_angle = -45;

knee_joint4_init_angle = 60;
knee_joint4_max_angle = 135;
knee_joint4_min_angle = -45;

% % =========================================================================
% % 除冰机械臂基于极大熵平滑的极小极大化 Jerk 最优轨迹规划主程序
% % k=1 第一层（奇数层）水平扫掠轨迹
% % 中间途径点的角速度和角加速度通过 Jerk 连续性约束由优化器求解
% % =========================================================================
% clear; clc; close all;
% 
% %% 1. 系统参数初始化
% robot = init_params(); 
% dyn_robot = init_dyn_params(); 
% 
% R_safe = 0.308;    % 避让半径 (m)
% T_air_max = 10.8;  % 空压机单次供气最大运行时间 (s)
% 
% w = [0.8, 1.0, 0.6, 0.9]; % 4个主动关节的抗冲击脆弱度归一化权重
% p = 50;                    % 极大熵平滑系数
% 
% %% 2. 根据扫掠公式生成第 k=1 层的 5 个途径点坐标 (O坐标系)
% k = 1;
% num_waypoints = 5;
% num_active_joints = 4;
% 
% R_traj = 0.361;                   % 扫掠半径 (m) = 361 mm
% theta_max = deg2rad(142);         % 最大扫掠角 142°
% h_s = 0.090;                      % 层间步距 (m) = 90 mm
% 
% P_O = zeros(num_waypoints, 3);
% for i = 1:num_waypoints
%     angle_i = theta_max * (i/2 - 3/2);
%     P_O(i, 1) = R_traj * cos(angle_i);   % U_i
%     P_O(i, 2) = R_traj * sin(angle_i);   % V_i
%     P_O(i, 3) = (k - 1) * h_s;           % W_i
% end
% 
% fprintf('=== O坐标系中 5 个途径点 (单位: m) ===\n');
% for i = 1:num_waypoints
%     fprintf('P%d: U=%.4f, V=%.4f, W=%.4f\n', i, P_O(i,1), P_O(i,2), P_O(i,3));
% end
% 
% %% 3. 通过齐次变换矩阵将 O 坐标系转换到 W 坐标系
% T_O_to_W = [-1,  0,  0,  1.35;
%              0, -1,  0,  0;
%              0,  0,  1,  1.80;
%              0,  0,  0,  1];
% 
% P_W = zeros(num_waypoints, 3);
% for i = 1:num_waypoints
%     P_homo = [P_O(i,:)'; 1];
%     P_W_homo = T_O_to_W * P_homo;
%     P_W(i,:) = P_W_homo(1:3)';
% end
% 
% fprintf('\n=== W坐标系中 5 个途径点 (单位: m) ===\n');
% for i = 1:num_waypoints
%     fprintf('P%d: X=%.4f, Y=%.4f, Z=%.4f\n', i, P_W(i,1), P_W(i,2), P_W(i,3));
% end
% 
% %% 4. 逆运动学求解 5 个途径点的关节角度
% joint_angles = zeros(num_waypoints, num_active_joints);
% for i = 1:num_waypoints
%     XT = P_W(i, 1);
%     YT = P_W(i, 2);
%     ZT = P_W(i, 3);
%     [theta0, theta1, theta4, theta5] = IK_deicing(XT, YT, ZT, robot);
%     joint_angles(i, :) = [theta0, theta1, theta4, theta5];
% end
% 
% fprintf('\n=== 逆运动学解 (单位: deg) ===\n');
% for i = 1:num_waypoints
%     fprintf('P%d: th0=%.2f, th1=%.2f, th4=%.2f, th5=%.2f\n', i, ...
%         rad2deg(joint_angles(i,1)), rad2deg(joint_angles(i,2)), ...
%         rad2deg(joint_angles(i,3)), rad2deg(joint_angles(i,4)));
% end
% 
% %% 5. 构建优化变量
% % 优化变量 x = [dt1, dt2, dt3, dt4, omega_P2(1:4), alpha_P2(1:4),
% %                                    omega_P3(1:4), alpha_P3(1:4),
% %                                    omega_P4(1:4), alpha_P4(1:4)]
% % 共 4 + 3*8 = 28 个优化变量
% % 途径点角度 theta_waypoints 作为固定参数传入（由逆运动学确定）
% 
% num_segments = num_waypoints - 1; % 4段
% num_mid = num_waypoints - 2;      % 3个中间途径点
% n_vars = num_segments + num_mid * 2 * num_active_joints; % 28
% 
% % 初始值：时间均分，中间点速度/加速度用差分估算
% T0_each = T_air_max / num_segments * 0.6; % 每段约 1.62s，留余量
% T0 = T0_each * ones(1, num_segments);
% 
% omega0_mid = zeros(num_mid, num_active_joints);
% alpha0_mid = zeros(num_mid, num_active_joints);
% for mid_idx = 1:num_mid
%     wp_idx = mid_idx + 1; % P2, P3, P4 对应 waypoint 索引 2,3,4
%     delta_prev = joint_angles(wp_idx, :) - joint_angles(wp_idx - 1, :);
%     delta_next = joint_angles(wp_idx + 1, :) - joint_angles(wp_idx, :);
%     omega0_mid(mid_idx, :) = 0.5 * (delta_prev / T0_each + delta_next / T0_each);
% end
% 
% x0 = [T0, reshape([omega0_mid, alpha0_mid]', 1, [])];
% % 重排列：按 [omega_P2, alpha_P2, omega_P3, alpha_P3, omega_P4, alpha_P4] 排列
% mid_init = zeros(1, num_mid * 2 * num_active_joints);
% for mid_idx = 1:num_mid
%     base = (mid_idx - 1) * 2 * num_active_joints;
%     mid_init(base + 1 : base + num_active_joints) = omega0_mid(mid_idx, :);
%     mid_init(base + num_active_joints + 1 : base + 2 * num_active_joints) = alpha0_mid(mid_idx, :);
% end
% x0 = [T0, mid_init];
% 
% % 上下界
% lb_T = 0.2 * ones(1, num_segments);
% ub_T = T_air_max * ones(1, num_segments);
% lb_omega = -5.0 * ones(1, num_mid * num_active_joints); % 角速度上下界 (rad/s)
% ub_omega =  5.0 * ones(1, num_mid * num_active_joints);
% lb_alpha = -20.0 * ones(1, num_mid * num_active_joints); % 角加速度上下界 (rad/s^2)
% ub_alpha =  20.0 * ones(1, num_mid * num_active_joints);
% 
% % 按 [omega_P2, alpha_P2, omega_P3, alpha_P3, ...] 交错排列上下界
% lb_mid = zeros(1, num_mid * 2 * num_active_joints);
% ub_mid = zeros(1, num_mid * 2 * num_active_joints);
% for mid_idx = 1:num_mid
%     base = (mid_idx - 1) * 2 * num_active_joints;
%     lb_mid(base + 1 : base + num_active_joints) = lb_omega((mid_idx-1)*num_active_joints + 1 : mid_idx*num_active_joints);
%     ub_mid(base + 1 : base + num_active_joints) = ub_omega((mid_idx-1)*num_active_joints + 1 : mid_idx*num_active_joints);
%     lb_mid(base + num_active_joints + 1 : base + 2*num_active_joints) = lb_alpha((mid_idx-1)*num_active_joints + 1 : mid_idx*num_active_joints);
%     ub_mid(base + num_active_joints + 1 : base + 2*num_active_joints) = ub_alpha((mid_idx-1)*num_active_joints + 1 : mid_idx*num_active_joints);
% end
% 
% lb = [lb_T, lb_mid];
% ub = [ub_T, ub_mid];
% 
% %% 6. 优化求解器设置 (SQP算法)
% % 线性不等式约束：总时间 sum(T) <= T_air_max
% A_lin = [ones(1, num_segments), zeros(1, n_vars - num_segments)];
% b_lin = T_air_max;
% 
% nonlcon = @(x) nonlcon_deicing(x, joint_angles, robot, R_safe, num_active_joints);
% objective = @(x) obj_jerk_entropy(x, joint_angles, w, p, num_active_joints);
% 
% options = optimoptions('fmincon', 'Algorithm', 'sqp', ...
%     'Display', 'iter', 'MaxIterations', 500, 'MaxFunctionEvaluations', 50000, ...
%     'StepTolerance', 1e-6, 'OptimalityTolerance', 1e-6, ...
%     'ConstraintTolerance', 1e-6);
% 
% %% 7. 运行 fmincon 求解最优时间分配与中间点边界条件
% disp('--- 开始极小极大化 Jerk 最优轨迹规划求解 ---');
% disp('   优化变量: 4段时间 + 3个中间途径点的角速度和角加速度 (共28个变量)');
% disp('   等式约束: Jerk在中间途径点处连续 (12个等式)');
% [x_opt, fval, exitflag, output] = fmincon(objective, x0, A_lin, b_lin, [], [], lb, ub, nonlcon, options);
% 
% T_opt = x_opt(1:4);
% mid_opt = x_opt(5:end);
% 
% % 重建完整的边界条件
% omega_opt = zeros(num_waypoints, num_active_joints);
% alpha_opt = zeros(num_waypoints, num_active_joints);
% for mid_idx = 1:num_mid
%     base = (mid_idx - 1) * 2 * num_active_joints;
%     omega_opt(mid_idx + 1, :) = mid_opt(base + 1 : base + num_active_joints);
%     alpha_opt(mid_idx + 1, :) = mid_opt(base + num_active_joints + 1 : base + 2 * num_active_joints);
% end
% 
% disp('--- 优化完成 ---');
% fprintf('退出标志: %d\n', exitflag);
% fprintf('最优插补时间: ');
% for s = 1:num_segments
%     fprintf('dt%d=%.3fs  ', s, T_opt(s));
% end
% fprintf('\n总运行时间: %.3fs (限制 <= %.1fs)\n', sum(T_opt), T_air_max);
% 
% fprintf('\n=== 中间途径点优化后的边界条件 ===\n');
% for mid_idx = 1:num_mid
%     wp_idx = mid_idx + 1;
%     fprintf('P%d: omega = [%.4f, %.4f, %.4f, %.4f] rad/s\n', wp_idx, omega_opt(wp_idx,:));
%     fprintf('    alpha = [%.4f, %.4f, %.4f, %.4f] rad/s^2\n', alpha_opt(wp_idx,:));
% end
% 
% %% 8. 构建 waypoints 结构体用于后续计算
% waypoints(num_waypoints) = struct('theta', [], 'omega', [], 'alpha', []);
% for i = 1:num_waypoints
%     waypoints(i).theta = joint_angles(i, :);
%     waypoints(i).omega = omega_opt(i, :);
%     waypoints(i).alpha = alpha_opt(i, :);
% end
% 
% 
% %% 9. 轨迹与动力学数据计算
% t_step = 0.02; 
% % ===== 【新增】：定义末端打冰扰动参数 =====
% f_rot = 25;                    % 模拟马达旋转激振频率 25Hz
% A_dist = [2.0; 5.0; 5.0; 5.0]; % 映射到四个关节的周期性扰动幅值 (N.m)，基座较小，连杆受力大
% noise_level = 1.0;             % 随机噪声幅值 (N.m)
% % ==========================================
% t_global = [];
% TH_all = []; OM_all = []; AL_all = []; JK_all = []; TAU_all = [];
% XYZ_all = [];
% 
% current_t = 0;
% for seg = 1:num_segments
%     dt = T_opt(seg);
%     t_seq = 0:t_step:dt;
% 
%     TH_start = waypoints(seg).theta;   OM_start = waypoints(seg).omega;   AL_start = waypoints(seg).alpha;
%     TH_end   = waypoints(seg+1).theta; OM_end   = waypoints(seg+1).omega; AL_end   = waypoints(seg+1).alpha;
% 
%     n_pts = length(t_seq);
%     if seg < num_segments
%         n_pts = n_pts - 1;
%     end
% 
%     for idx = 1:n_pts
%         t = t_seq(idx);
%         t_global(end+1) = current_t + t;
% 
%         th_t = zeros(1,4); om_t = zeros(1,4); al_t = zeros(1,4); jk_t = zeros(1,4);
% 
%         for j_idx = 1:4
%             [th_t(j_idx), om_t(j_idx), al_t(j_idx), jk_t(j_idx)] = traj_5th_order(...
%                 t, dt, TH_start(j_idx), OM_start(j_idx), AL_start(j_idx), ...
%                 TH_end(j_idx), OM_end(j_idx), AL_end(j_idx));
%         end
% 
%         TH_all(end+1, :) = th_t; OM_all(end+1, :) = om_t;
%         AL_all(end+1, :) = al_t; JK_all(end+1, :) = jk_t;
% 
%         [XT_fk, YT_fk, ZT_fk] = FK_deicing(th_t(1), th_t(2), th_t(3), th_t(4), robot);
%         XYZ_all(end+1, :) = [XT_fk, YT_fk, ZT_fk];
% 
%         th0 = th_t(1); th1 = th_t(2); th4 = th_t(3); th5 = th_t(4);
%         l1 = dyn_robot.l(1); l2 = dyn_robot.l(2); l3 = dyn_robot.l(3); 
%         l4 = dyn_robot.l(4); l5 = dyn_robot.l(5);
% 
%         P_val = l5*cos(th5) + l4*cos(th4) - l1*cos(th1);
%         Q_val = l5*sin(th5) + l4*sin(th4) - l1*sin(th1);
%         U_val = P_val^2 + Q_val^2;
% 
%         K2 = (U_val + l2^2 - l3^2) / (2 * l2);
%         K3 = (l2^2 - U_val - l3^2) / (2 * l3);
% 
%         val2 = max(min(K2 / sqrt(U_val), 1), -1);
%         val3 = max(min(K3 / sqrt(U_val), 1), -1);
% 
%         th2 = atan2(Q_val, P_val) + acos(val2);
%         th3 = atan2(Q_val, P_val) + acos(val3);
% 
%         theta_full = [th1, th2, th3, th4, th5];
% 
%         partials = calc_jacobian_partials(theta_full, dyn_robot);
%         [~, G_torque] = dynamics_planar(theta_full, partials, dyn_robot);
%         tau_0 = dynamics_base(theta_full, [om_t(2), om_t(3), om_t(4)], om_t(1), al_t(1), partials, dyn_robot, 2.0);
% 
%         % TAU_all(end+1, :) = [tau_0, G_torque(1), G_torque(2), G_torque(3)];
%         % ===== 【修改】：计算加入扰动后的总力矩 =====
%         tau_nom = [tau_0; G_torque(1); G_torque(2); G_torque(3)]; % 标称力矩
%         tau_dist = A_dist .* sin(2 * pi * f_rot * t_global(end)) + noise_level * randn(4,1); % 扰动力矩
%         TAU_all(end+1, :) = (tau_nom + tau_dist)'; % 实际总力矩
%         % ==========================================
%     end
%     current_t = current_t + dt;
% end
% 
% %% 10. 验证 Jerk 连续性
% fprintf('\n=== Jerk 连续性验证 (中间途径点处) ===\n');
% for mid_idx = 1:num_mid
%     wp_idx = mid_idx + 1;
%     seg_prev = mid_idx;
%     seg_next = mid_idx + 1;
%     fprintf('P%d:\n', wp_idx);
%     for j = 1:num_active_joints
%         [~, ~, ~, jerk_prev] = traj_5th_order(...
%             T_opt(seg_prev), T_opt(seg_prev), ...
%             waypoints(seg_prev).theta(j), waypoints(seg_prev).omega(j), waypoints(seg_prev).alpha(j), ...
%             waypoints(seg_prev+1).theta(j), waypoints(seg_prev+1).omega(j), waypoints(seg_prev+1).alpha(j));
%         [~, ~, ~, jerk_next] = traj_5th_order(...
%             0, T_opt(seg_next), ...
%             waypoints(seg_next).theta(j), waypoints(seg_next).omega(j), waypoints(seg_next).alpha(j), ...
%             waypoints(seg_next+1).theta(j), waypoints(seg_next+1).omega(j), waypoints(seg_next+1).alpha(j));
%         fprintf('  关节%d: Jerk左=%.4f, Jerk右=%.4f, 差=%.2e\n', j, jerk_prev, jerk_next, abs(jerk_prev - jerk_next));
%     end
% end
% 
% %% 11. 普通五次多项式轨迹计算（保证 C2 连续，但不做 Jerk 连续/最优化）
% % 均分时间，通过速度/加速度连续性条件求解中间途径点的 omega 和 alpha
% T_conv = sum(T_opt) / num_segments * ones(1, num_segments);
% 
% % 对每个关节独立求解中间途径点的速度和加速度
% % 五次多项式在每段两端有 6 个系数，由 (theta, omega, alpha) 的起止值确定。
% % C2 连续条件：在中间途径点处，前一段末端的 theta/omega/alpha 等于后一段起始值。
% % theta 已由逆运动学确定；omega 和 alpha 是未知量。
% % 起止点 (P1, P5) 的 omega=0, alpha=0。
% % 对 3 个中间点，每个关节有 omega_i 和 alpha_i 共 6 个未知量。
% % 无额外约束 (不施加 Jerk 连续)，自由度不足以唯一确定。
% % 采用三次样条思路：对关节角用三次样条插值获得中间点的 omega 和 alpha，
% % 这是最常用的"普通"五次多项式分段插值方式。
% 
% omega_conv = zeros(num_waypoints, num_active_joints);
% alpha_conv = zeros(num_waypoints, num_active_joints);
% 
% for j = 1:num_active_joints
%     th_j = joint_angles(:, j);  % 5个途径点的关节角
%     t_wp = [0, cumsum(T_conv)]; % 途径点时刻
% 
%     % 用三次样条拟合关节角随时间的变化，端点自然边界 (二阶导=0)
%     pp = csape(t_wp, th_j', 'variational');
%     % 从样条中提取中间途径点处的一阶导 (omega) 和二阶导 (alpha)
%     pp_d1 = fnder(pp, 1);
%     pp_d2 = fnder(pp, 2);
%     for i = 1:num_waypoints
%         omega_conv(i, j) = fnval(pp_d1, t_wp(i));
%         alpha_conv(i, j) = fnval(pp_d2, t_wp(i));
%     end
% end
% 
% % 起止点强制为零（自然启停）
% omega_conv(1, :) = 0;  omega_conv(end, :) = 0;
% alpha_conv(1, :) = 0;  alpha_conv(end, :) = 0;
% 
% wp_conv(num_waypoints) = struct('theta', [], 'omega', [], 'alpha', []);
% for i = 1:num_waypoints
%     wp_conv(i).theta = joint_angles(i, :);
%     wp_conv(i).omega = omega_conv(i, :);
%     wp_conv(i).alpha = alpha_conv(i, :);
% end
% 
% fprintf('\n=== 普通五次多项式轨迹 (C2连续, 均分时间, 无Jerk优化) ===\n');
% fprintf('各段时间: ');
% for s = 1:num_segments
%     fprintf('dt%d=%.3fs  ', s, T_conv(s));
% end
% fprintf('\n');
% fprintf('中间途径点边界条件 (三次样条推导):\n');
% for mid_idx = 1:num_mid
%     wp_idx = mid_idx + 1;
%     fprintf('P%d: omega = [%.4f, %.4f, %.4f, %.4f] rad/s\n', wp_idx, omega_conv(wp_idx,:));
%     fprintf('    alpha = [%.4f, %.4f, %.4f, %.4f] rad/s^2\n', alpha_conv(wp_idx,:));
% end
% 
% t_global_conv = [];
% TH_conv = []; OM_conv = []; AL_conv = []; JK_conv = [];
% XYZ_conv = [];
% 
% current_t = 0;
% for seg = 1:num_segments
%     dt = T_conv(seg);
%     t_seq = 0:t_step:dt;
% 
%     TH_s = wp_conv(seg).theta;   OM_s = wp_conv(seg).omega;   AL_s = wp_conv(seg).alpha;
%     TH_e = wp_conv(seg+1).theta; OM_e = wp_conv(seg+1).omega; AL_e = wp_conv(seg+1).alpha;
% 
%     n_pts = length(t_seq);
%     if seg < num_segments
%         n_pts = n_pts - 1;
%     end
% 
%     for idx = 1:n_pts
%         t = t_seq(idx);
%         t_global_conv(end+1) = current_t + t;
% 
%         th_t = zeros(1,4); om_t = zeros(1,4); al_t = zeros(1,4); jk_t = zeros(1,4);
%         for j_idx = 1:4
%             [th_t(j_idx), om_t(j_idx), al_t(j_idx), jk_t(j_idx)] = traj_5th_order(...
%                 t, dt, TH_s(j_idx), OM_s(j_idx), AL_s(j_idx), ...
%                 TH_e(j_idx), OM_e(j_idx), AL_e(j_idx));
%         end
% 
%         TH_conv(end+1, :) = th_t; OM_conv(end+1, :) = om_t;
%         AL_conv(end+1, :) = al_t; JK_conv(end+1, :) = jk_t;
% 
%         [XT_fk, YT_fk, ZT_fk] = FK_deicing(th_t(1), th_t(2), th_t(3), th_t(4), robot);
% 
%         % ===== 【新增】：计算普通五次的动力学与扰动 =====
%         th0=th_t(1); th1=th_t(2); th4=th_t(3); th5=th_t(4);
%         l1=dyn_robot.l(1); l2=dyn_robot.l(2); l3=dyn_robot.l(3); l4=dyn_robot.l(4); l5=dyn_robot.l(5);
%         P_val = l5*cos(th5) + l4*cos(th4) - l1*cos(th1);
%         Q_val = l5*sin(th5) + l4*sin(th4) - l1*sin(th1);
%         U_val = P_val^2 + Q_val^2;
%         val2 = max(min((U_val+l2^2-l3^2)/(2*l2)/sqrt(U_val), 1), -1);
%         val3 = max(min((l2^2-U_val-l3^2)/(2*l3)/sqrt(U_val), 1), -1);
%         th2 = atan2(Q_val, P_val) + acos(val2);
%         th3 = atan2(Q_val, P_val) + acos(val3);
%         theta_full = [th1, th2, th3, th4, th5];
% 
%         partials = calc_jacobian_partials(theta_full, dyn_robot);
%         [~, G_torque] = dynamics_planar(theta_full, partials, dyn_robot);
%         tau_0 = dynamics_base(theta_full, [om_t(2), om_t(3), om_t(4)], om_t(1), al_t(1), partials, dyn_robot, 2.0);
% 
%         tau_nom = [tau_0; G_torque(1); G_torque(2); G_torque(3)];
%         tau_dist = A_dist .* sin(2 * pi * f_rot * t_global_conv(end)) + noise_level * randn(4,1);
% 
%         if ~exist('TAU_conv', 'var'), TAU_conv = []; end
%         TAU_conv(end+1, :) = (tau_nom + tau_dist)';
%         % ==============================================
%     end
%     current_t = current_t + dt;
% end
% 
% % 验证普通轨迹的连续性
% fprintf('\n=== 普通五次多项式 连续性验证 (中间途径点) ===\n');
% for mid_idx = 1:num_mid
%     wp_idx = mid_idx + 1;
%     fprintf('P%d:\n', wp_idx);
%     for j = 1:num_active_joints
%         [~, om_L, al_L, jk_L] = traj_5th_order(...
%             T_conv(mid_idx), T_conv(mid_idx), ...
%             wp_conv(mid_idx).theta(j), wp_conv(mid_idx).omega(j), wp_conv(mid_idx).alpha(j), ...
%             wp_conv(mid_idx+1).theta(j), wp_conv(mid_idx+1).omega(j), wp_conv(mid_idx+1).alpha(j));
%         [~, om_R, al_R, jk_R] = traj_5th_order(...
%             0, T_conv(mid_idx+1), ...
%             wp_conv(mid_idx+1).theta(j), wp_conv(mid_idx+1).omega(j), wp_conv(mid_idx+1).alpha(j), ...
%             wp_conv(mid_idx+2).theta(j), wp_conv(mid_idx+2).omega(j), wp_conv(mid_idx+2).alpha(j));
%         fprintf('  关节%d: omega差=%.2e, alpha差=%.2e, Jerk差=%.4f\n', j, ...
%             abs(om_L - om_R), abs(al_L - al_R), abs(jk_L - jk_R));
%     end
% end
% 
% %% 12. 三次多项式 Jerk 最优轨迹规划
% % 优化变量: x3 = [dt1..dt4, omega_P2(1:4), omega_P3(1:4), omega_P4(1:4)]
% % 共 4 + 3*4 = 16 个优化变量
% % 等式约束: 加速度在中间途径点连续 (3×4=12 个)
% fprintf('\n--- 开始三次多项式 Jerk 最优轨迹规划求解 ---\n');
% 
% n_vars_3rd = num_segments + num_mid * num_active_joints; % 16
% 
% T0_3rd = T_air_max / num_segments * 0.6 * ones(1, num_segments);
% omega0_3rd = zeros(1, num_mid * num_active_joints);
% for mid_idx = 1:num_mid
%     wp_idx = mid_idx + 1;
%     delta_prev = joint_angles(wp_idx, :) - joint_angles(wp_idx - 1, :);
%     delta_next = joint_angles(wp_idx + 1, :) - joint_angles(wp_idx, :);
%     base = (mid_idx - 1) * num_active_joints;
%     omega0_3rd(base + 1 : base + num_active_joints) = ...
%         0.5 * (delta_prev / T0_3rd(1) + delta_next / T0_3rd(1));
% end
% x0_3rd = [T0_3rd, omega0_3rd];
% 
% lb_3rd = [0.2 * ones(1, num_segments), -5.0 * ones(1, num_mid * num_active_joints)];
% ub_3rd = [T_air_max * ones(1, num_segments),  5.0 * ones(1, num_mid * num_active_joints)];
% 
% A_lin_3rd = [ones(1, num_segments), zeros(1, num_mid * num_active_joints)];
% b_lin_3rd = T_air_max;
% 
% nonlcon_3rd = @(x) nonlcon_deicing_3rd(x, joint_angles, robot, R_safe, num_active_joints);
% objective_3rd = @(x) obj_jerk_entropy_3rd(x, joint_angles, w, p, num_active_joints);
% 
% options_3rd = optimoptions('fmincon', 'Algorithm', 'sqp', ...
%     'Display', 'iter', 'MaxIterations', 500, 'MaxFunctionEvaluations', 50000, ...
%     'StepTolerance', 1e-6, 'OptimalityTolerance', 1e-6, ...
%     'ConstraintTolerance', 1e-6);
% 
% [x3_opt, fval_3rd, exitflag_3rd, ~] = fmincon(objective_3rd, x0_3rd, ...
%     A_lin_3rd, b_lin_3rd, [], [], lb_3rd, ub_3rd, nonlcon_3rd, options_3rd);
% 
% T_3rd = x3_opt(1:4);
% mid_omega_3rd = x3_opt(5:end);
% 
% omega_3rd_all = zeros(num_waypoints, num_active_joints);
% for mid_idx = 1:num_mid
%     base = (mid_idx - 1) * num_active_joints;
%     omega_3rd_all(mid_idx + 1, :) = mid_omega_3rd(base + 1 : base + num_active_joints);
% end
% 
% fprintf('--- 三次多项式 Jerk 最优求解完成 ---\n');
% fprintf('退出标志: %d\n', exitflag_3rd);
% fprintf('最优插补时间: ');
% for s = 1:num_segments
%     fprintf('dt%d=%.3fs  ', s, T_3rd(s));
% end
% fprintf('\n总运行时间: %.3fs\n', sum(T_3rd));
% for mid_idx = 1:num_mid
%     wp_idx = mid_idx + 1;
%     fprintf('P%d: omega = [%.4f, %.4f, %.4f, %.4f] rad/s\n', wp_idx, omega_3rd_all(wp_idx,:));
% end
% 
% % 采样轨迹数据
% t_global_3rd = [];
% TH_3rd = []; OM_3rd = []; AL_3rd = []; JK_3rd = [];
% XYZ_3rd = [];
% 
% current_t = 0;
% for seg = 1:num_segments
%     dt = T_3rd(seg);
%     t_seq = 0:t_step:dt;
% 
%     TH_s = joint_angles(seg, :);
%     OM_s = omega_3rd_all(seg, :);
%     TH_e = joint_angles(seg+1, :);
%     OM_e = omega_3rd_all(seg+1, :);
% 
%     n_pts = length(t_seq);
%     if seg < num_segments
%         n_pts = n_pts - 1;
%     end
% 
%     for idx = 1:n_pts
%         t = t_seq(idx);
%         t_global_3rd(end+1) = current_t + t;
% 
%         th_t = zeros(1,4); om_t = zeros(1,4); al_t = zeros(1,4); jk_t = zeros(1,4);
%         for j_idx = 1:4
%             [th_t(j_idx), om_t(j_idx), al_t(j_idx), jk_t(j_idx)] = traj_3rd_order(...
%                 t, dt, TH_s(j_idx), OM_s(j_idx), TH_e(j_idx), OM_e(j_idx));
%         end
% 
%         TH_3rd(end+1, :) = th_t; OM_3rd(end+1, :) = om_t;
%         AL_3rd(end+1, :) = al_t; JK_3rd(end+1, :) = jk_t;
% 
%         [XT_fk, YT_fk, ZT_fk] = FK_deicing(th_t(1), th_t(2), th_t(3), th_t(4), robot);
%         XYZ_3rd(end+1, :) = [XT_fk, YT_fk, ZT_fk];
%     end
%     current_t = current_t + dt;
% end
% 
% % 验证三次多项式的连续性
% fprintf('\n=== 三次Jerk最优 连续性验证 (中间途径点) ===\n');
% for mid_idx = 1:num_mid
%     wp_idx = mid_idx + 1;
%     fprintf('P%d:\n', wp_idx);
%     for j = 1:num_active_joints
%         [~, om_L, al_L, jk_L] = traj_3rd_order(...
%             T_3rd(mid_idx), T_3rd(mid_idx), ...
%             joint_angles(mid_idx, j), omega_3rd_all(mid_idx, j), ...
%             joint_angles(mid_idx+1, j), omega_3rd_all(mid_idx+1, j));
%         [~, om_R, al_R, jk_R] = traj_3rd_order(...
%             0, T_3rd(mid_idx+1), ...
%             joint_angles(mid_idx+1, j), omega_3rd_all(mid_idx+1, j), ...
%             joint_angles(mid_idx+2, j), omega_3rd_all(mid_idx+2, j));
%         fprintf('  关节%d: omega差=%.2e, alpha差=%.2e, Jerk差=%.4f\n', j, ...
%             abs(om_L - om_R), abs(al_L - al_R), abs(jk_L - jk_R));
%     end
% end
% % ===== 【新增】：计算三次最优的动力学与扰动 =====
%         th0=th_t(1); th1=th_t(2); th4=th_t(3); th5=th_t(4);
%         l1=dyn_robot.l(1); l2=dyn_robot.l(2); l3=dyn_robot.l(3); l4=dyn_robot.l(4); l5=dyn_robot.l(5);
%         P_val = l5*cos(th5) + l4*cos(th4) - l1*cos(th1);
%         Q_val = l5*sin(th5) + l4*sin(th4) - l1*sin(th1);
%         U_val = P_val^2 + Q_val^2;
%         val2 = max(min((U_val+l2^2-l3^2)/(2*l2)/sqrt(U_val), 1), -1);
%         val3 = max(min((l2^2-U_val-l3^2)/(2*l3)/sqrt(U_val), 1), -1);
%         th2 = atan2(Q_val, P_val) + acos(val2);
%         th3 = atan2(Q_val, P_val) + acos(val3);
%         theta_full = [th1, th2, th3, th4, th5];
% 
%         partials = calc_jacobian_partials(theta_full, dyn_robot);
%         [~, G_torque] = dynamics_planar(theta_full, partials, dyn_robot);
%         % 注意：三次多项式的 alpha 存在阶跃跳变，这会导致这里的力矩也发生跳变，正好体现它的劣势
%         tau_0 = dynamics_base(theta_full, [om_t(2), om_t(3), om_t(4)], om_t(1), al_t(1), partials, dyn_robot, 2.0);
% 
%         tau_nom = [tau_0; G_torque(1); G_torque(2); G_torque(3)];
%         tau_dist = A_dist .* sin(2 * pi * f_rot * t_global_3rd(end)) + noise_level * randn(4,1);
% 
%         if ~exist('TAU_3rd', 'var'), TAU_3rd = []; end
%         TAU_3rd(end+1, :) = (tau_nom + tau_dist)';
%         % ==============================================
% 
% %% 13. 三种方法对比可视化
% 
% % 全局字体设置：统一使用宋体，字号12，不加粗
% set(0, 'DefaultAxesFontName',     'SimSun');
% set(0, 'DefaultAxesFontSize',     12);
% set(0, 'DefaultAxesFontWeight',   'normal');
% set(0, 'DefaultTextFontName',     'SimSun');
% set(0, 'DefaultTextFontSize',     12);
% set(0, 'DefaultTextFontWeight',   'normal');
% set(0, 'DefaultLegendFontName',   'SimSun');
% set(0, 'DefaultLegendFontSize',   12);
% set(0, 'DefaultLegendFontWeight', 'normal');
% 
% joint_labels = {'基座 \theta_0', '关节O_1 \theta_1', '关节D \theta_4', '关节O_5 \theta_5'};
% colors = {'r', 'g', 'b', 'k'};
% 
% % --- 图1: 加速度对比 (4个关节各一个子图) ---
% figure('Name', '加速度对比 (三种方法)', 'Position', [50, 50, 1100, 900]);
% for j = 1:4
%     subplot(4, 1, j); hold on; grid on;
%     h1 = plot(t_global,      AL_all(:, j),  '-',  'Color', colors{j}, 'LineWidth', 2.0);
%     h2 = plot(t_global_conv, AL_conv(:, j), '--', 'Color', colors{j}, 'LineWidth', 1.5);
%     h3 = plot(t_global_3rd,  AL_3rd(:, j),  ':',  'Color', colors{j}, 'LineWidth', 1.8);
%     ylabel('rad/s^2');
%     if j == 1
%         title('加速度对比: 五次Jerk最优 (实线) / 普通五次 (虚线) / 三次Jerk最优 (点线)');
%     end
%     legend([h1, h2, h3], ...
%         {[joint_labels{j}, ' 五次Jerk最优'], ...
%          [joint_labels{j}, ' 普通五次'], ...
%          [joint_labels{j}, ' 三次Jerk最优']}, ...
%         'Orientation', 'horizontal', 'Location', 'best');
% end
% xlabel('时间 (s)');
% saveas(gcf, 'compare_acceleration.png');
% 
% % --- 图2: Jerk 对比 (4个关节各一个子图) ---
% figure('Name', 'Jerk对比 (三种方法)', 'Position', [50, 50, 1100, 900]);
% for j = 1:4
%     subplot(4, 1, j); hold on; grid on;
%     h1 = plot(t_global,      JK_all(:, j),  '-',  'Color', colors{j}, 'LineWidth', 2.0);
%     h2 = plot(t_global_conv, JK_conv(:, j), '--', 'Color', colors{j}, 'LineWidth', 1.5);
%     h3 = plot(t_global_3rd,  JK_3rd(:, j),  ':',  'Color', colors{j}, 'LineWidth', 1.8);
%     ylabel('rad/s^3');
%     if j == 1
%         title('Jerk对比: 五次Jerk最优 (实线) / 普通五次 (虚线) / 三次Jerk最优 (点线)');
%     end
%     legend([h1, h2, h3], ...
%         {[joint_labels{j}, ' 五次Jerk最优'], ...
%          [joint_labels{j}, ' 普通五次'], ...
%          [joint_labels{j}, ' 三次Jerk最优']}, ...
%         'Orientation', 'horizontal', 'Location', 'best');
% end
% xlabel('时间 (s)');
% saveas(gcf, 'compare_jerk.png');
% 
% % --- 图3: 末端三维轨迹对比 ---
% figure('Name', '末端轨迹对比 (三种方法)', 'Position', [100, 100, 900, 700]);
% plot3(XYZ_all(:,1),  XYZ_all(:,2),  XYZ_all(:,3),  'b-',  'LineWidth', 2.5);
% hold on;
% plot3(XYZ_conv(:,1), XYZ_conv(:,2), XYZ_conv(:,3), 'r--', 'LineWidth', 2.0);
% plot3(XYZ_3rd(:,1),  XYZ_3rd(:,2),  XYZ_3rd(:,3),  'm:',  'LineWidth', 2.0);
% for i = 1:num_waypoints
%     plot3(P_W(i,1), P_W(i,2), P_W(i,3), 'ko', 'MarkerSize', 10, 'MarkerFaceColor', [0.2 0.8 0.2]);
%     text(P_W(i,1), P_W(i,2), P_W(i,3)+0.02, sprintf('P%d', i));
% end
% grid on; axis equal;
% xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
% title('末端轨迹: 五次Jerk最优(蓝实) / 普通五次(红虚) / 三次Jerk最优(紫点)');
% legend('五次Jerk最优', '普通五次多项式', '三次Jerk最优', '途径点', 'Location', 'best');
% view(30, 25);
% saveas(gcf, 'compare_trajectory_3d.png');
% % --- 【新增】图4: 带扰动的驱动力矩对比 (重点用于论文展示) ---
% figure('Name', '驱动力矩对比 (带扰动)', 'Position', [50, 50, 1100, 900]);
% for j = 1:4
%     subplot(4, 1, j); hold on; grid on;
%     % 绘制力矩：普通五次(灰色细虚线) vs 三次最优(淡红色点线) vs 五次最优(彩色粗实线)
%     h2 = plot(t_global_conv, TAU_conv(:, j), '--', 'Color', [0.6 0.6 0.6], 'LineWidth', 1.0); 
%     h3 = plot(t_global_3rd,  TAU_3rd(:, j),  ':',  'Color', [0.8 0.4 0.4], 'LineWidth', 1.0); 
%     h1 = plot(t_global,      TAU_all(:, j),  '-',  'Color', colors{j},     'LineWidth', 1.8);
% 
%     ylabel('力矩 (N.m)');
%     if j == 1
%         title('带末端打冰激振扰动的工作力矩对比 (五次Jerk最优能更好地吸收震荡)');
%     end
%     legend([h1, h2, h3], ...
%         {[joint_labels{j}, ' 五次Jerk最优 (平稳)'], ...
%          [joint_labels{j}, ' 普通五次 (波动大)'], ...
%          [joint_labels{j}, ' 三次Jerk最优 (有跳变)']}, ...
%         'Orientation', 'horizontal', 'Location', 'best');
% end
% xlabel('时间 (s)');
% saveas(gcf, 'compare_torque_disturbance.png');
% 
% % --- 打印三种方法峰值对比统计 ---
% fprintf('\n=== 三种方法 加速度与 Jerk 峰值对比 ===\n');
% fprintf('%-20s  %14s  %14s  %14s\n', '', '五次Jerk最优', '普通五次', '三次Jerk最优');
% fprintf('--- 加速度峰值 (rad/s^2) ---\n');
% for j = 1:4
%     p5opt  = max(abs(AL_all(:, j)));
%     p5conv = max(abs(AL_conv(:, j)));
%     p3opt  = max(abs(AL_3rd(:, j)));
%     fprintf('%-20s  %14.4f  %14.4f  %14.4f\n', joint_labels{j}, p5opt, p5conv, p3opt);
% end
% fprintf('--- Jerk 峰值 (rad/s^3) ---\n');
% for j = 1:4
%     p5opt  = max(abs(JK_all(:, j)));
%     p5conv = max(abs(JK_conv(:, j)));
%     p3opt  = max(abs(JK_3rd(:, j)));
%     fprintf('%-20s  %14.4f  %14.4f  %14.4f\n', joint_labels{j}, p5opt, p5conv, p3opt);
% end
% 
% fprintf('\n=== k=1层 三种轨迹规划对比完成 ===\n');
% %% 14. 渲染并生成机械臂 3D 运动动画
% % 传入五次最优轨迹的关节数据 TH_all，机器人参数，末端轨迹 XYZ_all，以及时间步长
% animate_deicing_robot(TH_all, robot, XYZ_all, t_step);
% =========================================================================
% 除冰机械臂基于极大熵平滑的极小极大化 Jerk 最优轨迹规划主程序
% 包含：轨迹规划优化、运动学解算、带扰动的刚体动力学仿真、对比可视化
% =========================================================================
clear; clc; close all;

%% 1. 系统参数初始化
robot = init_params(); 
dyn_robot = init_dyn_params(); 

R_safe = 0.308;    % 避让半径 (m)
T_air_max = 10.8;  % 空压机单次供气最大运行时间 (s)

%% 1.5 电机参数（后续脆弱度计算用）
motor_params.tau_max = [83.0, 100.0, 83.0, 100.0]; % [基座θ₀, θ₁, θ₄, θ₅]
motor_params.I_base  = 2.0;
p = 50;                    % 极大熵平滑系数
% 注：脆弱度 w 在第 4 节 IK 求解后、沿初始轨迹采样计算（见第 5 节前）

%% 2. 根据扫掠公式生成第 k=1 层的 5 个途径点坐标 (O坐标系)
k = 1;
num_waypoints = 5;
num_active_joints = 4;

R_traj = 0.361;                   % 扫掠半径 (m) = 361 mm
theta_max = deg2rad(142);         % 最大扫掠角 142°
h_s = 0.090;                      % 层间步距 (m) = 90 mm

P_O = zeros(num_waypoints, 3);
for i = 1:num_waypoints
    angle_i = theta_max * (i/2 - 3/2);
    P_O(i, 1) = R_traj * cos(angle_i);   % U_i
    P_O(i, 2) = R_traj * sin(angle_i);   % V_i
    P_O(i, 3) = (k - 1) * h_s;           % W_i
end

fprintf('=== O坐标系中 5 个途径点 (单位: m) ===\n');
for i = 1:num_waypoints
    fprintf('P%d: U=%.4f, V=%.4f, W=%.4f\n', i, P_O(i,1), P_O(i,2), P_O(i,3));
end

%% 3. 通过齐次变换矩阵将 O 坐标系转换到 W 坐标系
T_O_to_W = [-1,  0,  0,  1.35;
             0, -1,  0,  0;
             0,  0,  1,  1.80;
             0,  0,  0,  1];

P_W = zeros(num_waypoints, 3);
for i = 1:num_waypoints
    P_homo = [P_O(i,:)'; 1];
    P_W_homo = T_O_to_W * P_homo;
    P_W(i,:) = P_W_homo(1:3)';
end

fprintf('\n=== W坐标系中 5 个途径点 (单位: m) ===\n');
for i = 1:num_waypoints
    fprintf('P%d: X=%.4f, Y=%.4f, Z=%.4f\n', i, P_W(i,1), P_W(i,2), P_W(i,3));
end

%% 4. 逆运动学求解 5 个途径点的关节角度
joint_angles = zeros(num_waypoints, num_active_joints);
for i = 1:num_waypoints
    XT = P_W(i, 1);
    YT = P_W(i, 2);
    ZT = P_W(i, 3);
    [theta0, theta1, theta4, theta5] = IK_deicing(XT, YT, ZT, robot);
    joint_angles(i, :) = [theta0, theta1, theta4, theta5];
end

fprintf('\n=== 逆运动学解 (单位: deg) ===\n');
for i = 1:num_waypoints
    fprintf('P%d: th0=%.2f, th1=%.2f, th4=%.2f, th5=%.2f\n', i, ...
        rad2deg(joint_angles(i,1)), rad2deg(joint_angles(i,2)), ...
        rad2deg(joint_angles(i,3)), rad2deg(joint_angles(i,4)));
end

%% 4.5 沿初始轨迹（均分时间 + 三次样条）计算关节冲击脆弱度
num_segments = num_waypoints - 1;
T_init_each = T_air_max / num_segments;
T_init = T_init_each * ones(1, num_segments);
t_wp_init = [0, cumsum(T_init)];

omega_init = zeros(num_waypoints, num_active_joints);
alpha_init = zeros(num_waypoints, num_active_joints);
for j = 1:num_active_joints
    pp_init = csape(t_wp_init, joint_angles(:, j)', 'variational');
    pp_d1 = fnder(pp_init, 1);
    pp_d2 = fnder(pp_init, 2);
    for mid_idx = 1:(num_waypoints - 2)
        omega_init(mid_idx+1, j) = fnval(pp_d1, t_wp_init(mid_idx+1));
        alpha_init(mid_idx+1, j) = fnval(pp_d2, t_wp_init(mid_idx+1));
    end
end

wp_init = struct('theta', {}, 'omega', {}, 'alpha', {});
for i = 1:num_waypoints
    wp_init(i).theta = joint_angles(i, :);
    wp_init(i).omega = omega_init(i, :);
    wp_init(i).alpha = alpha_init(i, :);
end

t_step_vuln = 0.02;
J_diag_traj = [];
G_abs_traj = [];
for seg = 1:num_segments
    t_seg = 0:t_step_vuln:T_init(seg);
    if t_seg(end) < T_init(seg), t_seg = [t_seg, T_init(seg)]; end
    for ki = 1:length(t_seg)
        th_t = zeros(1, num_active_joints);
        for jj = 1:num_active_joints
            th_t(jj) = traj_5th_order(t_seg(ki), T_init(seg), ...
                wp_init(seg).theta(jj), wp_init(seg).omega(jj), wp_init(seg).alpha(jj), ...
                wp_init(seg+1).theta(jj), wp_init(seg+1).omega(jj), wp_init(seg+1).alpha(jj));
        end
        [J_d, G_v, ok] = compute_inertia_at(th_t(2), th_t(3), th_t(4), dyn_robot, motor_params.I_base);
        if ok
            J_diag_traj(end+1, :) = J_d;
            G_abs_traj(end+1, :) = [0, abs(G_v(1)), abs(G_v(2)), abs(G_v(3))];
        end
    end
end

J_ii_max_traj = max(J_diag_traj);
tau_hold_traj = max(G_abs_traj);
tau_net_traj = motor_params.tau_max - tau_hold_traj;
V_traj = J_ii_max_traj ./ tau_net_traj;
w = V_traj / max(V_traj);

vuln_results = struct();
vuln_results.J_diag_max = J_ii_max_traj;
vuln_results.tau_hold = tau_hold_traj;
vuln_results.net_torque = tau_net_traj;

joint_names_vuln = {'基座θ₀', '关节θ₁', '关节θ₄', '关节θ₅'};
fprintf('\n========== 沿初始轨迹计算的关节冲击脆弱度 ==========\n');
fprintf('%-10s %10s %10s %10s %10s %8s %8s\n', '关节', 'J_ii_max', 'tau_max', 'tau_hold', 'tau_net', 'V_i', 'V_bar');
fprintf('----------------------------------------------------------------------\n');
for i = 1:4
    fprintf('%-10s %10.2f %10.1f %10.2f %10.2f %8.4f %8.4f\n', ...
        joint_names_vuln{i}, J_ii_max_traj(i), motor_params.tau_max(i), ...
        tau_hold_traj(i), tau_net_traj(i), V_traj(i), w(i));
end
fprintf('归一化脆弱度权重 w = [%.4f, %.4f, %.4f, %.4f]\n\n', w);

%% 5. 构建优化变量
num_mid = num_waypoints - 2;      % 3个中间途径点
n_vars = num_segments + num_mid * 2 * num_active_joints; % 28

T0_each = T_air_max / num_segments * 0.6; % 初始值：约1.62s
T0 = T0_each * ones(1, num_segments);

omega0_mid = zeros(num_mid, num_active_joints);
alpha0_mid = zeros(num_mid, num_active_joints);
for mid_idx = 1:num_mid
    wp_idx = mid_idx + 1; 
    delta_prev = joint_angles(wp_idx, :) - joint_angles(wp_idx - 1, :);
    delta_next = joint_angles(wp_idx + 1, :) - joint_angles(wp_idx, :);
    omega0_mid(mid_idx, :) = 0.5 * (delta_prev / T0_each + delta_next / T0_each);
end

mid_init = zeros(1, num_mid * 2 * num_active_joints);
for mid_idx = 1:num_mid
    base = (mid_idx - 1) * 2 * num_active_joints;
    mid_init(base + 1 : base + num_active_joints) = omega0_mid(mid_idx, :);
    mid_init(base + num_active_joints + 1 : base + 2 * num_active_joints) = alpha0_mid(mid_idx, :);
end
x0 = [T0, mid_init];

lb_T = 0.2 * ones(1, num_segments);
ub_T = T_air_max * ones(1, num_segments);
lb_omega = -5.0 * ones(1, num_mid * num_active_joints);
ub_omega =  5.0 * ones(1, num_mid * num_active_joints);
lb_alpha = -20.0 * ones(1, num_mid * num_active_joints);
ub_alpha =  20.0 * ones(1, num_mid * num_active_joints);

lb_mid = zeros(1, num_mid * 2 * num_active_joints);
ub_mid = zeros(1, num_mid * 2 * num_active_joints);
for mid_idx = 1:num_mid
    base = (mid_idx - 1) * 2 * num_active_joints;
    lb_mid(base + 1 : base + num_active_joints) = lb_omega((mid_idx-1)*num_active_joints + 1 : mid_idx*num_active_joints);
    ub_mid(base + 1 : base + num_active_joints) = ub_omega((mid_idx-1)*num_active_joints + 1 : mid_idx*num_active_joints);
    lb_mid(base + num_active_joints + 1 : base + 2*num_active_joints) = lb_alpha((mid_idx-1)*num_active_joints + 1 : mid_idx*num_active_joints);
    ub_mid(base + num_active_joints + 1 : base + 2*num_active_joints) = ub_alpha((mid_idx-1)*num_active_joints + 1 : mid_idx*num_active_joints);
end

lb = [lb_T, lb_mid];
ub = [ub_T, ub_mid];

%% 6. 优化求解器设置 (SQP算法)
A_lin = [ones(1, num_segments), zeros(1, n_vars - num_segments)];
b_lin = T_air_max;

nonlcon = @(x) nonlcon_deicing(x, joint_angles, robot, R_safe, num_active_joints);
objective = @(x) obj_jerk_entropy(x, joint_angles, w, p, num_active_joints);

options = optimoptions('fmincon', 'Algorithm', 'sqp', ...
    'Display', 'iter', 'MaxIterations', 500, 'MaxFunctionEvaluations', 50000, ...
    'StepTolerance', 1e-6, 'OptimalityTolerance', 1e-6, ...
    'ConstraintTolerance', 1e-6);

%% 7. 运行 fmincon 求解最优时间分配与中间点边界条件
disp('--- 开始极小极大化 Jerk 最优轨迹规划求解 ---');
[x_opt, fval, exitflag, output] = fmincon(objective, x0, A_lin, b_lin, [], [], lb, ub, nonlcon, options);

T_opt = x_opt(1:4);
mid_opt = x_opt(5:end);

omega_opt = zeros(num_waypoints, num_active_joints);
alpha_opt = zeros(num_waypoints, num_active_joints);
for mid_idx = 1:num_mid
    base = (mid_idx - 1) * 2 * num_active_joints;
    omega_opt(mid_idx + 1, :) = mid_opt(base + 1 : base + num_active_joints);
    alpha_opt(mid_idx + 1, :) = mid_opt(base + num_active_joints + 1 : base + 2 * num_active_joints);
end

disp('--- 优化完成 ---');
fprintf('最优插补时间: dt1=%.3fs dt2=%.3fs dt3=%.3fs dt4=%.3fs\n', T_opt(1), T_opt(2), T_opt(3), T_opt(4));

%% 8. 构建 waypoints 结构体
waypoints(num_waypoints) = struct('theta', [], 'omega', [], 'alpha', []);
for i = 1:num_waypoints
    waypoints(i).theta = joint_angles(i, :);
    waypoints(i).omega = omega_opt(i, :);
    waypoints(i).alpha = alpha_opt(i, :);
end

%% 9. 轨迹与动力学数据计算（五次Jerk最优 + 扰动）
t_step = 0.02; 
% ===== 定义末端打冰激振扰动参数 =====
% 旋转绳绕竖直轴旋转, 击打冰柱
% 冲击力方向: T点与冰柱连线在水平面的垂线方向(绳子切向速度方向)
% 冲击力时域: 周期性脉冲
f_rot = 25;                    % 旋转绳转频 25Hz
F_peak = 30.0;                 % 单次冲击峰值力 (N), >= 20N 破碎阈值
duty_ratio = 0.15;             % 脉冲占空比
noise_level_F = 3.0;           % 冰柱破碎随机扰动力 (N)
% 冰柱/导线中心在W坐标系下的位置 (O坐标系原点变换到W系)
P_ice_W = (T_O_to_W * [0;0;0;1])';
P_ice_W = P_ice_W(1:3);       % [1.35, 0, 1.80]
% ==================================

t_global = [];
TH_all = []; OM_all = []; AL_all = []; JK_all = []; TAU_all = [];
XYZ_all = [];

current_t = 0;
for seg = 1:num_segments
    dt = T_opt(seg);
    t_seq = 0:t_step:dt;
    
    TH_start = waypoints(seg).theta;   OM_start = waypoints(seg).omega;   AL_start = waypoints(seg).alpha;
    TH_end   = waypoints(seg+1).theta; OM_end   = waypoints(seg+1).omega; AL_end   = waypoints(seg+1).alpha;
    
    n_pts = length(t_seq);
    if seg < num_segments, n_pts = n_pts - 1; end
    
    for idx = 1:n_pts
        t = t_seq(idx);
        t_global(end+1) = current_t + t;
        
        th_t = zeros(1,4); om_t = zeros(1,4); al_t = zeros(1,4); jk_t = zeros(1,4);
        for j_idx = 1:4
            [th_t(j_idx), om_t(j_idx), al_t(j_idx), jk_t(j_idx)] = traj_5th_order(...
                t, dt, TH_start(j_idx), OM_start(j_idx), AL_start(j_idx), ...
                TH_end(j_idx), OM_end(j_idx), AL_end(j_idx));
        end
        
        TH_all(end+1, :) = th_t; OM_all(end+1, :) = om_t;
        AL_all(end+1, :) = al_t; JK_all(end+1, :) = jk_t;
        
        [XT_fk, YT_fk, ZT_fk] = FK_deicing(th_t(1), th_t(2), th_t(3), th_t(4), robot);
        XYZ_all(end+1, :) = [XT_fk, YT_fk, ZT_fk];
        
        % 刚体动力学计算
        th0 = th_t(1); th1 = th_t(2); th4 = th_t(3); th5 = th_t(4);
        l1 = dyn_robot.l(1); l2 = dyn_robot.l(2); l3 = dyn_robot.l(3); l4 = dyn_robot.l(4); l5 = dyn_robot.l(5);
        
        P_val = l5*cos(th5) + l4*cos(th4) - l1*cos(th1);
        Q_val = l5*sin(th5) + l4*sin(th4) - l1*sin(th1);
        U_val = P_val^2 + Q_val^2;
        val2 = max(min((U_val+l2^2-l3^2)/(2*l2)/sqrt(U_val), 1), -1);
        val3 = max(min((l2^2-U_val-l3^2)/(2*l3)/sqrt(U_val), 1), -1);
        th2 = atan2(Q_val, P_val) + acos(val2);
        th3 = atan2(Q_val, P_val) + acos(val3);
        theta_full = [th1, th2, th3, th4, th5];
        
        partials = calc_jacobian_partials(theta_full, dyn_robot);
        [~, G_torque] = dynamics_planar(theta_full, partials, dyn_robot);
        tau_0 = dynamics_base(theta_full, [om_t(2), om_t(3), om_t(4)], om_t(1), al_t(1), partials, dyn_robot, 2.0);
        
        tau_nom = [tau_0; G_torque(1); G_torque(2); G_torque(3)]; 
        % 冲击力方向: T→冰柱连线在水平面内的垂线(绳子切向)
        r_TI = P_ice_W - [XT_fk, YT_fk, ZT_fk];
        r_h = [r_TI(1); r_TI(2); 0];
        r_h_norm = norm(r_h);
        if r_h_norm > 1e-6
            e_radial = r_h / r_h_norm;
            e_tang = [-e_radial(2); e_radial(1); 0];
        else
            e_tang = [0; 1; 0];
        end
        phi_rot = mod(f_rot * t_global(end), 1);
        if phi_rot < duty_ratio
            F_pulse = F_peak * cos(pi * phi_rot / duty_ratio);
        else
            F_pulse = 0;
        end
        F_T = F_pulse * e_tang + noise_level_F * randn(3,1);
        J_T = calc_endpoint_jacobian(th_t(1), theta_full, robot, dyn_robot);
        tau_dist = J_T * F_T;
        TAU_all(end+1, :) = (tau_nom + tau_dist)'; 
    end
    current_t = current_t + dt;
end

%% 11. 普通五次多项式轨迹计算（C2连续，无Jerk优化，均分时间）
T_conv = sum(T_opt) / num_segments * ones(1, num_segments);
omega_conv = zeros(num_waypoints, num_active_joints);
alpha_conv = zeros(num_waypoints, num_active_joints);

for j = 1:num_active_joints
    th_j = joint_angles(:, j);  
    t_wp = [0, cumsum(T_conv)]; 
    pp = csape(t_wp, th_j', 'variational');
    pp_d1 = fnder(pp, 1);
    pp_d2 = fnder(pp, 2);
    for i = 1:num_waypoints
        omega_conv(i, j) = fnval(pp_d1, t_wp(i));
        alpha_conv(i, j) = fnval(pp_d2, t_wp(i));
    end
end
omega_conv(1, :) = 0;  omega_conv(end, :) = 0;
alpha_conv(1, :) = 0;  alpha_conv(end, :) = 0;

wp_conv(num_waypoints) = struct('theta', [], 'omega', [], 'alpha', []);
for i = 1:num_waypoints
    wp_conv(i).theta = joint_angles(i, :);
    wp_conv(i).omega = omega_conv(i, :);
    wp_conv(i).alpha = alpha_conv(i, :);
end

t_global_conv = [];
TH_conv = []; OM_conv = []; AL_conv = []; JK_conv = [];
XYZ_conv = [];
TAU_conv = []; 

current_t = 0;
for seg = 1:num_segments
    dt = T_conv(seg);
    t_seq = 0:t_step:dt;

    TH_s = wp_conv(seg).theta;   OM_s = wp_conv(seg).omega;   AL_s = wp_conv(seg).alpha;
    TH_e = wp_conv(seg+1).theta; OM_e = wp_conv(seg+1).omega; AL_e = wp_conv(seg+1).alpha;

    n_pts = length(t_seq);
    if seg < num_segments, n_pts = n_pts - 1; end

    for idx = 1:n_pts
        t = t_seq(idx);
        t_global_conv(end+1) = current_t + t;

        th_t = zeros(1,4); om_t = zeros(1,4); al_t = zeros(1,4); jk_t = zeros(1,4);
        for j_idx = 1:4
            [th_t(j_idx), om_t(j_idx), al_t(j_idx), jk_t(j_idx)] = traj_5th_order(...
                t, dt, TH_s(j_idx), OM_s(j_idx), AL_s(j_idx), ...
                TH_e(j_idx), OM_e(j_idx), AL_e(j_idx));
        end

        TH_conv(end+1, :) = th_t; OM_conv(end+1, :) = om_t;
        AL_conv(end+1, :) = al_t; JK_conv(end+1, :) = jk_t;

        [XT_fk, YT_fk, ZT_fk] = FK_deicing(th_t(1), th_t(2), th_t(3), th_t(4), robot);
        XYZ_conv(end+1, :) = [XT_fk, YT_fk, ZT_fk]; % 补充末端坐标

        % 普通五次动力学与扰动
        th0=th_t(1); th1=th_t(2); th4=th_t(3); th5=th_t(4);
        P_val = l5*cos(th5) + l4*cos(th4) - l1*cos(th1);
        Q_val = l5*sin(th5) + l4*sin(th4) - l1*sin(th1);
        U_val = P_val^2 + Q_val^2;
        val2 = max(min((U_val+l2^2-l3^2)/(2*l2)/sqrt(U_val), 1), -1);
        val3 = max(min((l2^2-U_val-l3^2)/(2*l3)/sqrt(U_val), 1), -1);
        th2 = atan2(Q_val, P_val) + acos(val2);
        th3 = atan2(Q_val, P_val) + acos(val3);
        theta_full = [th1, th2, th3, th4, th5];
        
        partials = calc_jacobian_partials(theta_full, dyn_robot);
        [~, G_torque] = dynamics_planar(theta_full, partials, dyn_robot);
        tau_0 = dynamics_base(theta_full, [om_t(2), om_t(3), om_t(4)], om_t(1), al_t(1), partials, dyn_robot, 2.0);
        
        tau_nom = [tau_0; G_torque(1); G_torque(2); G_torque(3)];
        [XT_c, YT_c, ZT_c] = FK_deicing(th_t(1), th_t(2), th_t(3), th_t(4), robot);
        r_TI = P_ice_W - [XT_c, YT_c, ZT_c];
        r_h = [r_TI(1); r_TI(2); 0];
        r_h_norm = norm(r_h);
        if r_h_norm > 1e-6
            e_radial = r_h / r_h_norm;
            e_tang = [-e_radial(2); e_radial(1); 0];
        else
            e_tang = [0; 1; 0];
        end
        phi_rot = mod(f_rot * t_global_conv(end), 1);
        if phi_rot < duty_ratio
            F_pulse = F_peak * cos(pi * phi_rot / duty_ratio);
        else
            F_pulse = 0;
        end
        F_T = F_pulse * e_tang + noise_level_F * randn(3,1);
        J_T = calc_endpoint_jacobian(th_t(1), theta_full, robot, dyn_robot);
        tau_dist = J_T * F_T;
        TAU_conv(end+1, :) = (tau_nom + tau_dist)';
    end
    current_t = current_t + dt;
end

%% 12. 三次多项式 Jerk 最优轨迹规划
fprintf('\n--- 开始三次多项式 Jerk 最优轨迹规划求解 ---\n');
n_vars_3rd = num_segments + num_mid * num_active_joints; 

T0_3rd = T_air_max / num_segments * 0.6 * ones(1, num_segments);
omega0_3rd = zeros(1, num_mid * num_active_joints);
for mid_idx = 1:num_mid
    wp_idx = mid_idx + 1;
    delta_prev = joint_angles(wp_idx, :) - joint_angles(wp_idx - 1, :);
    delta_next = joint_angles(wp_idx + 1, :) - joint_angles(wp_idx, :);
    base = (mid_idx - 1) * num_active_joints;
    omega0_3rd(base + 1 : base + num_active_joints) = 0.5 * (delta_prev / T0_3rd(1) + delta_next / T0_3rd(1));
end
x0_3rd = [T0_3rd, omega0_3rd];

lb_3rd = [0.2 * ones(1, num_segments), -5.0 * ones(1, num_mid * num_active_joints)];
ub_3rd = [T_air_max * ones(1, num_segments),  5.0 * ones(1, num_mid * num_active_joints)];
A_lin_3rd = [ones(1, num_segments), zeros(1, num_mid * num_active_joints)];
b_lin_3rd = T_air_max;

nonlcon_3rd = @(x) nonlcon_deicing_3rd(x, joint_angles, robot, R_safe, num_active_joints);
objective_3rd = @(x) obj_jerk_entropy_3rd(x, joint_angles, w, p, num_active_joints);

options_3rd = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'none');
[x3_opt, ~, ~, ~] = fmincon(objective_3rd, x0_3rd, A_lin_3rd, b_lin_3rd, [], [], lb_3rd, ub_3rd, nonlcon_3rd, options_3rd);

T_3rd = x3_opt(1:4);
mid_omega_3rd = x3_opt(5:end);
omega_3rd_all = zeros(num_waypoints, num_active_joints);
for mid_idx = 1:num_mid
    base = (mid_idx - 1) * num_active_joints;
    omega_3rd_all(mid_idx + 1, :) = mid_omega_3rd(base + 1 : base + num_active_joints);
end

t_global_3rd = [];
TH_3rd = []; OM_3rd = []; AL_3rd = []; JK_3rd = [];
XYZ_3rd = [];
TAU_3rd = []; 

current_t = 0;
for seg = 1:num_segments
    dt = T_3rd(seg);
    t_seq = 0:t_step:dt;

    TH_s = joint_angles(seg, :); OM_s = omega_3rd_all(seg, :);
    TH_e = joint_angles(seg+1, :); OM_e = omega_3rd_all(seg+1, :);

    n_pts = length(t_seq);
    if seg < num_segments, n_pts = n_pts - 1; end

    for idx = 1:n_pts
        t = t_seq(idx);
        t_global_3rd(end+1) = current_t + t;

        th_t = zeros(1,4); om_t = zeros(1,4); al_t = zeros(1,4); jk_t = zeros(1,4);
        for j_idx = 1:4
            [th_t(j_idx), om_t(j_idx), al_t(j_idx), jk_t(j_idx)] = traj_3rd_order(...
                t, dt, TH_s(j_idx), OM_s(j_idx), TH_e(j_idx), OM_e(j_idx));
        end

        TH_3rd(end+1, :) = th_t; OM_3rd(end+1, :) = om_t;
        AL_3rd(end+1, :) = al_t; JK_3rd(end+1, :) = jk_t;

        [XT_fk, YT_fk, ZT_fk] = FK_deicing(th_t(1), th_t(2), th_t(3), th_t(4), robot);
        XYZ_3rd(end+1, :) = [XT_fk, YT_fk, ZT_fk]; % 补充末端坐标

        % 三次最优动力学与扰动
        th0=th_t(1); th1=th_t(2); th4=th_t(3); th5=th_t(4);
        P_val = l5*cos(th5) + l4*cos(th4) - l1*cos(th1);
        Q_val = l5*sin(th5) + l4*sin(th4) - l1*sin(th1);
        U_val = P_val^2 + Q_val^2;
        val2 = max(min((U_val+l2^2-l3^2)/(2*l2)/sqrt(U_val), 1), -1);
        val3 = max(min((l2^2-U_val-l3^2)/(2*l3)/sqrt(U_val), 1), -1);
        th2 = atan2(Q_val, P_val) + acos(val2);
        th3 = atan2(Q_val, P_val) + acos(val3);
        theta_full = [th1, th2, th3, th4, th5];
        
        partials = calc_jacobian_partials(theta_full, dyn_robot);
        [~, G_torque] = dynamics_planar(theta_full, partials, dyn_robot);
        tau_0 = dynamics_base(theta_full, [om_t(2), om_t(3), om_t(4)], om_t(1), al_t(1), partials, dyn_robot, 2.0);
        
        tau_nom = [tau_0; G_torque(1); G_torque(2); G_torque(3)];
        [XT_3, YT_3, ZT_3] = FK_deicing(th_t(1), th_t(2), th_t(3), th_t(4), robot);
        r_TI = P_ice_W - [XT_3, YT_3, ZT_3];
        r_h = [r_TI(1); r_TI(2); 0];
        r_h_norm = norm(r_h);
        if r_h_norm > 1e-6
            e_radial = r_h / r_h_norm;
            e_tang = [-e_radial(2); e_radial(1); 0];
        else
            e_tang = [0; 1; 0];
        end
        phi_rot = mod(f_rot * t_global_3rd(end), 1);
        if phi_rot < duty_ratio
            F_pulse = F_peak * cos(pi * phi_rot / duty_ratio);
        else
            F_pulse = 0;
        end
        F_T = F_pulse * e_tang + noise_level_F * randn(3,1);
        J_T = calc_endpoint_jacobian(th_t(1), theta_full, robot, dyn_robot);
        tau_dist = J_T * F_T;
        TAU_3rd(end+1, :) = (tau_nom + tau_dist)';
    end
    current_t = current_t + dt;
end

%% 12.5 五次多项式 Jerk 最优（均匀加权 w=[1,1,1,1]）
fprintf('\n--- 开始均匀加权五次 Jerk 最优轨迹规划求解 ---\n');
w_uniform = ones(1, num_active_joints);
objective_uni = @(x) obj_jerk_entropy(x, joint_angles, w_uniform, p, num_active_joints);
options_uni = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'none', ...
    'MaxIterations', 500, 'MaxFunctionEvaluations', 50000, ...
    'StepTolerance', 1e-6, 'OptimalityTolerance', 1e-6, 'ConstraintTolerance', 1e-6);
[x_uni, ~, exitflag_uni, output_uni] = fmincon(objective_uni, x0, A_lin, b_lin, [], [], lb, ub, nonlcon, options_uni);

T_uni = x_uni(1:4);
mid_uni = x_uni(5:end);
omega_uni = zeros(num_waypoints, num_active_joints);
alpha_uni = zeros(num_waypoints, num_active_joints);
for mid_idx = 1:num_mid
    base_u = (mid_idx - 1) * 2 * num_active_joints;
    omega_uni(mid_idx + 1, :) = mid_uni(base_u + 1 : base_u + num_active_joints);
    alpha_uni(mid_idx + 1, :) = mid_uni(base_u + num_active_joints + 1 : base_u + 2 * num_active_joints);
end

wp_uni(num_waypoints) = struct('theta', [], 'omega', [], 'alpha', []);
for i = 1:num_waypoints
    wp_uni(i).theta = joint_angles(i, :);
    wp_uni(i).omega = omega_uni(i, :);
    wp_uni(i).alpha = alpha_uni(i, :);
end

fprintf('均匀加权优化完成: exitflag=%d, 迭代=%d\n', exitflag_uni, output_uni.iterations);
fprintf('时间分配: [%.3f, %.3f, %.3f, %.3f]\n', T_uni);

t_global_uni = [];
TH_uni = []; OM_uni = []; AL_uni = []; JK_uni = [];
XYZ_uni = []; TAU_uni = [];

current_t = 0;
for seg = 1:num_segments
    dt = T_uni(seg);
    t_seq = 0:t_step:dt;
    TH_s = wp_uni(seg).theta;   OM_s = wp_uni(seg).omega;   AL_s = wp_uni(seg).alpha;
    TH_e = wp_uni(seg+1).theta; OM_e = wp_uni(seg+1).omega; AL_e = wp_uni(seg+1).alpha;
    n_pts = length(t_seq);
    if seg < num_segments, n_pts = n_pts - 1; end
    for idx = 1:n_pts
        t = t_seq(idx);
        t_global_uni(end+1) = current_t + t;
        th_t = zeros(1,4); om_t = zeros(1,4); al_t = zeros(1,4); jk_t = zeros(1,4);
        for j_idx = 1:4
            [th_t(j_idx), om_t(j_idx), al_t(j_idx), jk_t(j_idx)] = traj_5th_order(...
                t, dt, TH_s(j_idx), OM_s(j_idx), AL_s(j_idx), TH_e(j_idx), OM_e(j_idx), AL_e(j_idx));
        end
        TH_uni(end+1, :) = th_t; OM_uni(end+1, :) = om_t;
        AL_uni(end+1, :) = al_t; JK_uni(end+1, :) = jk_t;
        [XT_fk, YT_fk, ZT_fk] = FK_deicing(th_t(1), th_t(2), th_t(3), th_t(4), robot);
        XYZ_uni(end+1, :) = [XT_fk, YT_fk, ZT_fk];

        th0=th_t(1); th1=th_t(2); th4=th_t(3); th5=th_t(4);
        P_val = l5*cos(th5) + l4*cos(th4) - l1*cos(th1);
        Q_val = l5*sin(th5) + l4*sin(th4) - l1*sin(th1);
        U_val = P_val^2 + Q_val^2;
        val2 = max(min((U_val+l2^2-l3^2)/(2*l2)/sqrt(U_val), 1), -1);
        val3 = max(min((l2^2-U_val-l3^2)/(2*l3)/sqrt(U_val), 1), -1);
        th2 = atan2(Q_val, P_val) + acos(val2);
        th3 = atan2(Q_val, P_val) + acos(val3);
        theta_full = [th1, th2, th3, th4, th5];
        partials = calc_jacobian_partials(theta_full, dyn_robot);
        [~, G_torque] = dynamics_planar(theta_full, partials, dyn_robot);
        tau_0 = dynamics_base(theta_full, [om_t(2), om_t(3), om_t(4)], om_t(1), al_t(1), partials, dyn_robot, 2.0);
        tau_nom = [tau_0; G_torque(1); G_torque(2); G_torque(3)];
        [XT_u, YT_u, ZT_u] = FK_deicing(th_t(1), th_t(2), th_t(3), th_t(4), robot);
        r_TI = P_ice_W - [XT_u, YT_u, ZT_u];
        r_h = [r_TI(1); r_TI(2); 0]; r_h_norm = norm(r_h);
        if r_h_norm > 1e-6, e_radial = r_h/r_h_norm; e_tang = [-e_radial(2); e_radial(1); 0]; else, e_tang = [0;1;0]; end
        phi_rot = mod(f_rot * t_global_uni(end), 1);
        if phi_rot < duty_ratio, F_pulse = F_peak * cos(pi*phi_rot/duty_ratio); else, F_pulse = 0; end
        F_T = F_pulse * e_tang + noise_level_F * randn(3,1);
        J_T = calc_endpoint_jacobian(th_t(1), theta_full, robot, dyn_robot);
        tau_dist = J_T * F_T;
        TAU_uni(end+1, :) = (tau_nom + tau_dist)';
    end
    current_t = current_t + dt;
end

%% 13. 沿四条轨迹计算等效惯量、脆弱度、目标函数采样值
% 辅助函数: 给定关节角序列, 逐时刻计算惯量/脆弱度/归一化权重/目标函数采样
tau_max_vec = motor_params.tau_max;
I_base_val  = motor_params.I_base;

[J_time_opt,  V_time_opt,  W_time_opt,  Fp_sample_opt]  = calc_inertia_along_traj(TH_all,  JK_all,  w, p, dyn_robot, tau_max_vec, I_base_val);
[J_time_uni,  V_time_uni,  W_time_uni,  Fp_sample_uni]  = calc_inertia_along_traj(TH_uni,  JK_uni,  w, p, dyn_robot, tau_max_vec, I_base_val);
[J_time_conv, V_time_conv, W_time_conv, Fp_sample_conv] = calc_inertia_along_traj(TH_conv, JK_conv, w, p, dyn_robot, tau_max_vec, I_base_val);
[J_time_3rd,  V_time_3rd,  W_time_3rd,  Fp_sample_3rd]  = calc_inertia_along_traj(TH_3rd,  JK_3rd,  w, p, dyn_robot, tau_max_vec, I_base_val);

%% 14. 完整论文图表生成 (所有图保存 png + fig 格式)
set(0, 'DefaultAxesFontName',     'SimSun');
set(0, 'DefaultAxesFontSize',     12);
set(0, 'DefaultAxesFontWeight',   'normal');
set(0, 'DefaultTextFontName',     'SimSun');
set(0, 'DefaultTextFontSize',     12);
set(0, 'DefaultTextFontWeight',   'normal');
set(0, 'DefaultLegendFontName',   'SimSun');
set(0, 'DefaultLegendFontSize',   12);
set(0, 'DefaultLegendFontWeight', 'normal');

joint_labels = {'基座 \theta_0', '关节O_1 \theta_1', '关节D \theta_4', '关节O_5 \theta_5'};
colors = {'r', [0 0.6 0], 'b', [0.6 0 0.6]};
line_styles = {'-', '-.', '--', ':'};
method_names = {'五次Jerk最优(脆弱度加权)', '五次Jerk最优(均匀加权)', '普通五次', '三次Jerk最优'};
fig_dir = 'figures';
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end

t_wp_opt = [0, cumsum(T_opt)];
t_wp_conv = [0, cumsum(T_conv)];

% 辅助保存函数
save_both = @(fh, name) cellfun(@(f)f(), ...
    {@() saveas(fh, fullfile(fig_dir, [name, '.png'])), ...
     @() savefig(fh, fullfile(fig_dir, [name, '.fig']))});

% ========== 图1: 等效转动惯量随时间变化 (三种轨迹) ==========
inertia_plot_labels = {'I_{eq} (基座 \theta_0)', 'J_{11} (\theta_1)', ...
                       'J_{44} (\theta_4)', 'J_{55} (\theta_5)'};
fig1 = figure('Name', '等效转动惯量', 'Position', [50, 50, 1100, 900]);
for j = 1:4
    subplot(4, 1, j); hold on; grid on;
    h1 = plot(t_global,      J_time_opt(:, j),  '-',  'Color', colors{j}, 'LineWidth', 2.0);
    h2 = plot(t_global_uni,  J_time_uni(:, j),  '-.', 'Color', [0.0 0.5 0.8], 'LineWidth', 1.5);
    h3 = plot(t_global_conv, J_time_conv(:, j), '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5);
    h4 = plot(t_global_3rd,  J_time_3rd(:, j),  ':',  'Color', [0.8 0.4 0.4], 'LineWidth', 1.8);
    for kk = 1:length(t_wp_opt), xline(t_wp_opt(kk), ':', 'Color', [0.7 0.7 0.7], 'LineWidth', 0.5); end
    ylabel([inertia_plot_labels{j}, ' (kg\cdotm^2)']);
    if j == 1, title('等效转动惯量 J_{ii} 随时间变化 (四种规划方法对比)'); end
    if j == 4, xlabel('时间 t (s)'); end
    legend([h1 h2 h3 h4], method_names, 'Location', 'best');
end
save_both(fig1, 'inertia_vs_time');

% ========== 图2: 关节脆弱度 V_i 随时间变化 (四种轨迹) ==========
fig2 = figure('Name', '关节脆弱度V', 'Position', [50, 50, 1100, 900]);
for j = 1:4
    subplot(4, 1, j); hold on; grid on;
    h1 = plot(t_global,      V_time_opt(:, j),  '-',  'Color', colors{j}, 'LineWidth', 2.0);
    h2 = plot(t_global_uni,  V_time_uni(:, j),  '-.', 'Color', [0.0 0.5 0.8], 'LineWidth', 1.5);
    h3 = plot(t_global_conv, V_time_conv(:, j), '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5);
    h4 = plot(t_global_3rd,  V_time_3rd(:, j),  ':',  'Color', [0.8 0.4 0.4], 'LineWidth', 1.8);
    for kk = 1:length(t_wp_opt), xline(t_wp_opt(kk), ':', 'Color', [0.7 0.7 0.7], 'LineWidth', 0.5); end
    ylabel([joint_labels{j}]);
    if j == 1, title('关节冲击脆弱度 V_i = J_{ii} / (\tau_{max} - |\tau_{hold}|) 随时间变化'); end
    if j == 4, xlabel('时间 t (s)'); end
    legend([h1 h2 h3 h4], method_names, 'Location', 'best');
end
save_both(fig2, 'vulnerability_vs_time');

% ========== 图3: 归一化脆弱度 w_i 随时间变化 (四种轨迹) ==========
fig3 = figure('Name', '归一化权重w', 'Position', [50, 50, 1100, 900]);
for j = 1:4
    subplot(4, 1, j); hold on; grid on;
    h1 = plot(t_global,      W_time_opt(:, j),  '-',  'Color', colors{j}, 'LineWidth', 2.0);
    h2 = plot(t_global_uni,  W_time_uni(:, j),  '-.', 'Color', [0.0 0.5 0.8], 'LineWidth', 1.5);
    h3 = plot(t_global_conv, W_time_conv(:, j), '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5);
    h4 = plot(t_global_3rd,  W_time_3rd(:, j),  ':',  'Color', [0.8 0.4 0.4], 'LineWidth', 1.8);
    yline(w(j), 'k-.', 'LineWidth', 1.0);
    for kk = 1:length(t_wp_opt), xline(t_wp_opt(kk), ':', 'Color', [0.7 0.7 0.7], 'LineWidth', 0.5); end
    ylabel([joint_labels{j}]);
    if j == 1, title('归一化脆弱度权重 w_i(t) = V_i(t) / max(V) 随时间变化'); end
    if j == 4, xlabel('时间 t (s)'); end
    legend([h1 h2 h3 h4], method_names, 'Location', 'best');
end
save_both(fig3, 'weight_w_vs_time');

% ========== 图4: Jerk寻优目标函数采样值 w_i*Jerk_i^2 随时间 (四种轨迹) ==========
fig4 = figure('Name', 'Jerk目标函数采样值', 'Position', [50, 50, 1100, 900]);
for j = 1:4
    subplot(4, 1, j); hold on; grid on;
    h1 = plot(t_global,      Fp_sample_opt(:, j),  '-',  'Color', colors{j}, 'LineWidth', 2.0);
    h2 = plot(t_global_uni,  Fp_sample_uni(:, j),  '-.', 'Color', [0.0 0.5 0.8], 'LineWidth', 1.5);
    h3 = plot(t_global_conv, Fp_sample_conv(:, j), '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5);
    h4 = plot(t_global_3rd,  Fp_sample_3rd(:, j),  ':',  'Color', [0.8 0.4 0.4], 'LineWidth', 1.8);
    for kk = 1:length(t_wp_opt), xline(t_wp_opt(kk), ':', 'Color', [0.7 0.7 0.7], 'LineWidth', 0.5); end
    ylabel([joint_labels{j}]);
    if j == 1, title('目标函数采样值 w_i \cdot Jerk_i^2 随时间变化'); end
    if j == 4, xlabel('时间 t (s)'); end
    legend([h1 h2 h3 h4], method_names, 'Location', 'best');
end
save_both(fig4, 'obj_sample_vs_time');

% ========== 图5: 极大熵平滑后 Fp(t) 随时间 (四种轨迹) ==========
Fp_smooth_opt  = zeros(size(Fp_sample_opt,  1), 1);
Fp_smooth_uni  = zeros(size(Fp_sample_uni,  1), 1);
Fp_smooth_conv = zeros(size(Fp_sample_conv, 1), 1);
Fp_smooth_3rd  = zeros(size(Fp_sample_3rd,  1), 1);
for ii = 1:length(Fp_smooth_opt)
    x_m = Fp_sample_opt(ii, :);
    mx = max(x_m); Fp_smooth_opt(ii) = mx + (1/p)*log(sum(exp(p*(x_m - mx))));
end
for ii = 1:length(Fp_smooth_uni)
    x_m = Fp_sample_uni(ii, :);
    mx = max(x_m); Fp_smooth_uni(ii) = mx + (1/p)*log(sum(exp(p*(x_m - mx))));
end
for ii = 1:length(Fp_smooth_conv)
    x_m = Fp_sample_conv(ii, :);
    mx = max(x_m); Fp_smooth_conv(ii) = mx + (1/p)*log(sum(exp(p*(x_m - mx))));
end
for ii = 1:length(Fp_smooth_3rd)
    x_m = Fp_sample_3rd(ii, :);
    mx = max(x_m); Fp_smooth_3rd(ii) = mx + (1/p)*log(sum(exp(p*(x_m - mx))));
end

fig5 = figure('Name', '极大熵平滑Fp', 'Position', [50, 50, 1100, 400]);
hold on; grid on;
h1 = plot(t_global,      Fp_smooth_opt,  '-',  'Color', 'b', 'LineWidth', 2.0);
h2 = plot(t_global_uni,  Fp_smooth_uni,  '-.', 'Color', [0.0 0.5 0.8], 'LineWidth', 1.5);
h3 = plot(t_global_conv, Fp_smooth_conv, '--', 'Color', 'r', 'LineWidth', 1.5);
h4 = plot(t_global_3rd,  Fp_smooth_3rd,  ':',  'Color', 'm', 'LineWidth', 1.8);
for kk = 1:length(t_wp_opt), xline(t_wp_opt(kk), ':', 'Color', [0.7 0.7 0.7], 'LineWidth', 0.5); end
ylabel('F_p(t)');
title('极大熵平滑后的目标函数瞬时值 F_p(t) = MaxEntropy(w_i \cdot Jerk_i^2) 随时间变化');
xlabel('时间 t (s)');
legend([h1 h2 h3 h4], method_names, 'Location', 'best');
save_both(fig5, 'Fp_smooth_vs_time');

% ========== 图6: 关节角度随时间变化 ==========
fig6 = figure('Name', '关节角度', 'Position', [50, 50, 1100, 900]);
for j = 1:4
    subplot(4, 1, j); hold on; grid on;
    h1 = plot(t_global,      rad2deg(TH_all(:, j)),  '-',  'Color', colors{j}, 'LineWidth', 2.0);
    h2 = plot(t_global_uni,  rad2deg(TH_uni(:, j)),  '-.', 'Color', [0.0 0.5 0.8], 'LineWidth', 1.5);
    h3 = plot(t_global_conv, rad2deg(TH_conv(:, j)), '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5);
    h4 = plot(t_global_3rd,  rad2deg(TH_3rd(:, j)),  ':',  'Color', [0.8 0.4 0.4], 'LineWidth', 1.8);
    for kk = 1:length(t_wp_opt), xline(t_wp_opt(kk), ':', 'Color', [0.7 0.7 0.7], 'LineWidth', 0.5); end
    ylabel([joint_labels{j}, ' (\circ)']);
    if j == 1, title('关节角度随时间变化 (四种规划方法对比)'); end
    if j == 4, xlabel('时间 t (s)'); end
    legend([h1 h2 h3 h4], method_names, 'Location', 'best');
end
save_both(fig6, 'joint_angle');

% ========== 图7: 关节角速度随时间变化 ==========
fig7 = figure('Name', '关节角速度', 'Position', [50, 50, 1100, 900]);
for j = 1:4
    subplot(4, 1, j); hold on; grid on;
    h1 = plot(t_global,      OM_all(:, j),  '-',  'Color', colors{j}, 'LineWidth', 2.0);
    h2 = plot(t_global_uni,  OM_uni(:, j),  '-.', 'Color', [0.0 0.5 0.8], 'LineWidth', 1.5);
    h3 = plot(t_global_conv, OM_conv(:, j), '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5);
    h4 = plot(t_global_3rd,  OM_3rd(:, j),  ':',  'Color', [0.8 0.4 0.4], 'LineWidth', 1.8);
    for kk = 1:length(t_wp_opt), xline(t_wp_opt(kk), ':', 'Color', [0.7 0.7 0.7], 'LineWidth', 0.5); end
    ylabel([joint_labels{j}, ' (rad/s)']);
    if j == 1, title('关节角速度随时间变化 (四种规划方法对比)'); end
    if j == 4, xlabel('时间 t (s)'); end
    legend([h1 h2 h3 h4], method_names, 'Location', 'best');
end
save_both(fig7, 'joint_velocity');

% ========== 图8: 关节角加速度随时间变化 ==========
fig8 = figure('Name', '关节角加速度', 'Position', [50, 50, 1100, 900]);
for j = 1:4
    subplot(4, 1, j); hold on; grid on;
    h1 = plot(t_global,      AL_all(:, j),  '-',  'Color', colors{j}, 'LineWidth', 2.0);
    h2 = plot(t_global_uni,  AL_uni(:, j),  '-.', 'Color', [0.0 0.5 0.8], 'LineWidth', 1.5);
    h3 = plot(t_global_conv, AL_conv(:, j), '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5);
    h4 = plot(t_global_3rd,  AL_3rd(:, j),  ':',  'Color', [0.8 0.4 0.4], 'LineWidth', 1.8);
    for kk = 1:length(t_wp_opt), xline(t_wp_opt(kk), ':', 'Color', [0.7 0.7 0.7], 'LineWidth', 0.5); end
    ylabel([joint_labels{j}, ' (rad/s^2)']);
    if j == 1, title('关节角加速度随时间变化 (四种规划方法对比)'); end
    if j == 4, xlabel('时间 t (s)'); end
    legend([h1 h2 h3 h4], method_names, 'Location', 'best');
end
save_both(fig8, 'joint_acceleration');

% ========== 图9: 关节Jerk随时间变化 ==========
fig9 = figure('Name', '关节Jerk', 'Position', [50, 50, 1100, 900]);
for j = 1:4
    subplot(4, 1, j); hold on; grid on;
    h1 = plot(t_global,      JK_all(:, j),  '-',  'Color', colors{j}, 'LineWidth', 2.0);
    h2 = plot(t_global_uni,  JK_uni(:, j),  '-.', 'Color', [0.0 0.5 0.8], 'LineWidth', 1.5);
    h3 = plot(t_global_conv, JK_conv(:, j), '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5);
    h4 = plot(t_global_3rd,  JK_3rd(:, j),  ':',  'Color', [0.8 0.4 0.4], 'LineWidth', 1.8);
    for kk = 1:length(t_wp_opt), xline(t_wp_opt(kk), ':', 'Color', [0.7 0.7 0.7], 'LineWidth', 0.5); end
    ylabel([joint_labels{j}, ' (rad/s^3)']);
    if j == 1, title('关节Jerk(加加速度)随时间变化 (四种规划方法对比)'); end
    if j == 4, xlabel('时间 t (s)'); end
    legend([h1 h2 h3 h4], method_names, 'Location', 'best');
end
save_both(fig9, 'joint_jerk');

% ========== 图10: 末端三维轨迹对比（含安全避让区域） ==========
fig10 = figure('Name', '末端轨迹对比', 'Position', [100, 100, 900, 700]);

% 绘制绝缘子安全避让圆柱体
ice_center = [1.35, 0, 1.80];
theta_cyl = linspace(0, 2*pi, 80);
z_cyl_lo = 1.70; z_cyl_hi = 1.90;
x_cyl = ice_center(1) + R_safe * cos(theta_cyl);
y_cyl = ice_center(2) + R_safe * sin(theta_cyl);
[TH_cyl, Z_cyl] = meshgrid(theta_cyl, linspace(z_cyl_lo, z_cyl_hi, 2));
X_cyl = ice_center(1) + R_safe * cos(TH_cyl);
Y_cyl = ice_center(2) + R_safe * sin(TH_cyl);
h_surf = surf(X_cyl, Y_cyl, Z_cyl, 'FaceColor', [1 0.85 0.85], 'FaceAlpha', 0.3, ...
    'EdgeColor', [0.8 0.3 0.3], 'EdgeAlpha', 0.15); hold on;
plot3(x_cyl, y_cyl, ice_center(3)*ones(size(x_cyl)), '-', ...
    'Color', [0.8 0.2 0.2], 'LineWidth', 1.5);
plot3(ice_center(1), ice_center(2), ice_center(3), 'r+', 'MarkerSize', 12, 'LineWidth', 2);

% 绘制四种轨迹
h1 = plot3(XYZ_all(:,1),  XYZ_all(:,2),  XYZ_all(:,3),  'b-',  'LineWidth', 2.5);
h2 = plot3(XYZ_uni(:,1),  XYZ_uni(:,2),  XYZ_uni(:,3),  '-.',  'Color', [0.0 0.5 0.8], 'LineWidth', 2.0);
h3 = plot3(XYZ_conv(:,1), XYZ_conv(:,2), XYZ_conv(:,3), 'r--', 'LineWidth', 2.0);
h4 = plot3(XYZ_3rd(:,1),  XYZ_3rd(:,2),  XYZ_3rd(:,3),  'm:',  'LineWidth', 2.0);
for i = 1:num_waypoints
    plot3(P_W(i,1), P_W(i,2), P_W(i,3), 'ko', 'MarkerSize', 10, 'MarkerFaceColor', [0.2 0.8 0.2]);
    text(P_W(i,1), P_W(i,2), P_W(i,3)+0.02, sprintf('P_%d', i), 'FontSize', 11);
end
grid on; axis equal; xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('\fontname{SimSun}末端轨迹对比 (四种规划方法, 含安全避让区域)');
legend([h1 h2 h3 h4], {'\fontname{SimSun}五次Jerk最优(脆弱度)', '\fontname{SimSun}五次Jerk最优(均匀)', '\fontname{SimSun}普通五次', '\fontname{SimSun}三次Jerk最优'}, 'Location', 'best');
view(30, 25);
save_both(fig10, 'trajectory_3d');

% ========== 图11: 带扰动的驱动力矩对比 ==========
fig11 = figure('Name', '驱动力矩对比', 'Position', [50, 50, 1100, 900]);
for j = 1:4
    subplot(4, 1, j); hold on; grid on;
    h3 = plot(t_global_conv, TAU_conv(:, j), '--', 'Color', [0.6 0.6 0.6], 'LineWidth', 1.0);
    h4 = plot(t_global_3rd,  TAU_3rd(:, j),  ':',  'Color', [0.8 0.4 0.4], 'LineWidth', 1.0);
    h2 = plot(t_global_uni,  TAU_uni(:, j),  '-.', 'Color', [0.0 0.5 0.8], 'LineWidth', 1.2);
    h1 = plot(t_global,      TAU_all(:, j),  '-',  'Color', colors{j},     'LineWidth', 1.8);
    ylabel([joint_labels{j}, ' (N\cdotm)']);
    if j == 1, title('带末端打冰激振扰动的关节驱动力矩对比'); end
    if j == 4, xlabel('时间 t (s)'); end
    legend([h1 h2 h3 h4], method_names, 'Location', 'best');
end
save_both(fig11, 'joint_torque');

% ========== 打印Jerk峰值统计 ==========
fprintf('\n=== Jerk 峰值统计 (rad/s^3) ===\n');
fprintf('关节        五次Jerk(脆弱度)  五次Jerk(均匀)  普通五次  三次Jerk最优\n');
for j = 1:4
    fprintf('%-12s  %10.4f  %10.4f  %10.4f  %10.4f\n', ...
        ['Joint_', num2str(j)], max(abs(JK_all(:,j))), max(abs(JK_uni(:,j))), max(abs(JK_conv(:,j))), max(abs(JK_3rd(:,j))));
end

fprintf('\n=== 所有图表已保存至 figures/ 文件夹 (png + fig 格式) ===\n');

%% 17. 渲染并生成机械臂 3D 运动动画
% 取消下行注释可生成mp4视频
% animate_deicing_robot(TH_all, robot, XYZ_all, t_step);
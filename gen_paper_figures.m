% gen_paper_figures.m
% 生成第四章论文图表：标称力矩分析（无扰动）、Jerk对比、加速度对比等
% 所有图保存至 paper_figs/ 文件夹

clear; clc; close all;

%% ===================== 1. 系统参数 & 轨迹优化 =====================
robot = init_params();
dyn_robot = init_dyn_params();

R_safe = 0.308;
T_air_max = 10.8;

motor_params.tau_max = [83.0, 100.0, 83.0, 100.0];
motor_params.I_base  = 2.0;
p = 50;

k = 1;
num_waypoints = 5;
num_active_joints = 4;
num_segments = num_waypoints - 1;
num_mid = num_waypoints - 2;

R_traj = 0.361;
theta_max = deg2rad(142);
h_s = 0.090;

P_O = zeros(num_waypoints, 3);
for i = 1:num_waypoints
    angle_i = theta_max * (i/2 - 3/2);
    P_O(i, 1) = R_traj * cos(angle_i);
    P_O(i, 2) = R_traj * sin(angle_i);
    P_O(i, 3) = (k - 1) * h_s;
end

T_O_to_W = [-1,0,0,1.35; 0,-1,0,0; 0,0,1,1.80; 0,0,0,1];
P_W = zeros(num_waypoints, 3);
for i = 1:num_waypoints
    P_W_homo = T_O_to_W * [P_O(i,:)'; 1];
    P_W(i,:) = P_W_homo(1:3)';
end

joint_angles = zeros(num_waypoints, num_active_joints);
for i = 1:num_waypoints
    [theta0, theta1, theta4, theta5] = IK_deicing(P_W(i,1), P_W(i,2), P_W(i,3), robot);
    joint_angles(i, :) = [theta0, theta1, theta4, theta5];
end

%% ===================== 2. 沿初始轨迹计算脆弱度权重 =====================
T_init_each = T_air_max / num_segments;
T_init = T_init_each * ones(1, num_segments);
t_wp_init = [0, cumsum(T_init)];

omega_init = zeros(num_waypoints, num_active_joints);
alpha_init = zeros(num_waypoints, num_active_joints);
for j = 1:num_active_joints
    pp_init = csape(t_wp_init, joint_angles(:, j)', 'variational');
    pp_d1 = fnder(pp_init, 1); pp_d2 = fnder(pp_init, 2);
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
J_diag_traj = []; G_abs_traj = [];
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

fprintf('\n========== 关节冲击脆弱度 ==========\n');
fprintf('%-10s %10s %10s %10s %10s %8s %8s\n', '关节', 'J_ii_max', 'tau_max', 'tau_hold', 'tau_net', 'V_i', 'w_i');
joint_names = {'基座θ₀', '关节θ₁', '关节θ₄', '关节θ₅'};
for i = 1:4
    fprintf('%-10s %10.4f %10.1f %10.4f %10.4f %8.4f %8.4f\n', ...
        joint_names{i}, J_ii_max_traj(i), motor_params.tau_max(i), tau_hold_traj(i), tau_net_traj(i), V_traj(i), w(i));
end

%% ===================== 3. 构建优化变量 & 求解四种方法 =====================
n_vars = num_segments + num_mid * 2 * num_active_joints;
T0_each = T_air_max / num_segments * 0.6;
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
lb_mid = zeros(1, num_mid * 2 * num_active_joints);
ub_mid = zeros(1, num_mid * 2 * num_active_joints);
for mid_idx = 1:num_mid
    base = (mid_idx - 1) * 2 * num_active_joints;
    lb_mid(base + 1 : base + num_active_joints) = -5.0;
    ub_mid(base + 1 : base + num_active_joints) = 5.0;
    lb_mid(base + num_active_joints + 1 : base + 2*num_active_joints) = -20.0;
    ub_mid(base + num_active_joints + 1 : base + 2*num_active_joints) = 20.0;
end
lb = [lb_T, lb_mid]; ub = [ub_T, ub_mid];

A_lin = [ones(1, num_segments), zeros(1, n_vars - num_segments)];
b_lin = T_air_max;
nonlcon = @(x) nonlcon_deicing(x, joint_angles, robot, R_safe, num_active_joints);

sqp_opts = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'iter', ...
    'MaxIterations', 500, 'MaxFunctionEvaluations', 50000, ...
    'StepTolerance', 1e-6, 'OptimalityTolerance', 1e-6, 'ConstraintTolerance', 1e-6);
sqp_opts_quiet = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'none', ...
    'MaxIterations', 500, 'MaxFunctionEvaluations', 50000, ...
    'StepTolerance', 1e-6, 'OptimalityTolerance', 1e-6, 'ConstraintTolerance', 1e-6);

% --- 方法1: 五次Jerk最优(脆弱度加权) ---
fprintf('\n--- 求解: 五次Jerk最优(脆弱度加权) ---\n');
obj1 = @(x) obj_jerk_entropy(x, joint_angles, w, p, num_active_joints);
[x1, ~, ef1] = fmincon(obj1, x0, A_lin, b_lin, [], [], lb, ub, nonlcon, sqp_opts);
T_opt = x1(1:4);

% --- 方法2: 五次Jerk最优(均匀加权) ---
fprintf('\n--- 求解: 五次Jerk最优(均匀加权) ---\n');
w_uni = ones(1, num_active_joints);
obj2 = @(x) obj_jerk_entropy(x, joint_angles, w_uni, p, num_active_joints);
[x2, ~, ef2] = fmincon(obj2, x0, A_lin, b_lin, [], [], lb, ub, nonlcon, sqp_opts_quiet);
T_uni = x2(1:4);

% --- 方法3: 普通五次多项式 ---
T_conv = sum(T_opt) / num_segments * ones(1, num_segments);

% --- 方法4: 三次Jerk最优 ---
fprintf('\n--- 求解: 三次Jerk最优 ---\n');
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
lb_3rd = [0.2*ones(1,4), -5.0*ones(1,12)];
ub_3rd = [T_air_max*ones(1,4), 5.0*ones(1,12)];
A_lin_3rd = [ones(1,4), zeros(1,12)]; b_lin_3rd = T_air_max;
nonlcon_3rd = @(x) nonlcon_deicing_3rd(x, joint_angles, robot, R_safe, num_active_joints);
obj4 = @(x) obj_jerk_entropy_3rd(x, joint_angles, w, p, num_active_joints);
[x4, ~, ef4] = fmincon(obj4, x0_3rd, A_lin_3rd, b_lin_3rd, [], [], lb_3rd, ub_3rd, nonlcon_3rd, sqp_opts_quiet);
T_3rd = x4(1:4);

%% ===================== 4. 重建 waypoints =====================
% 方法1
mid1 = x1(5:end);
omega1 = zeros(num_waypoints, num_active_joints);
alpha1 = zeros(num_waypoints, num_active_joints);
for mid_idx = 1:num_mid
    base = (mid_idx-1)*2*num_active_joints;
    omega1(mid_idx+1,:) = mid1(base+1:base+num_active_joints);
    alpha1(mid_idx+1,:) = mid1(base+num_active_joints+1:base+2*num_active_joints);
end
for i = 1:num_waypoints
    wp1(i).theta = joint_angles(i,:); wp1(i).omega = omega1(i,:); wp1(i).alpha = alpha1(i,:);
end

% 方法2
mid2 = x2(5:end);
omega2 = zeros(num_waypoints, num_active_joints);
alpha2 = zeros(num_waypoints, num_active_joints);
for mid_idx = 1:num_mid
    base = (mid_idx-1)*2*num_active_joints;
    omega2(mid_idx+1,:) = mid2(base+1:base+num_active_joints);
    alpha2(mid_idx+1,:) = mid2(base+num_active_joints+1:base+2*num_active_joints);
end
for i = 1:num_waypoints
    wp2(i).theta = joint_angles(i,:); wp2(i).omega = omega2(i,:); wp2(i).alpha = alpha2(i,:);
end

% 方法3: 三次样条推导
omega_conv = zeros(num_waypoints, num_active_joints);
alpha_conv = zeros(num_waypoints, num_active_joints);
for j = 1:num_active_joints
    t_wp_c = [0, cumsum(T_conv)];
    pp_c = csape(t_wp_c, joint_angles(:,j)', 'variational');
    pp_d1 = fnder(pp_c,1); pp_d2 = fnder(pp_c,2);
    for i = 1:num_waypoints
        omega_conv(i,j) = fnval(pp_d1, t_wp_c(i));
        alpha_conv(i,j) = fnval(pp_d2, t_wp_c(i));
    end
end
omega_conv(1,:) = 0; omega_conv(end,:) = 0;
alpha_conv(1,:) = 0; alpha_conv(end,:) = 0;
for i = 1:num_waypoints
    wp3(i).theta = joint_angles(i,:); wp3(i).omega = omega_conv(i,:); wp3(i).alpha = alpha_conv(i,:);
end

% 方法4: 三次最优
mid4_omega = x4(5:end);
omega4 = zeros(num_waypoints, num_active_joints);
for mid_idx = 1:num_mid
    base = (mid_idx-1)*num_active_joints;
    omega4(mid_idx+1,:) = mid4_omega(base+1:base+num_active_joints);
end

%% ===================== 5. 采样四条轨迹（含标称力矩） =====================
t_step = 0.01;
l1 = dyn_robot.l(1); l2_d = dyn_robot.l(2); l3_d = dyn_robot.l(3); l4_d = dyn_robot.l(4); l5_d = dyn_robot.l(5);

% 辅助函数: 采样五次多项式轨迹 + 完整标称力矩 (惯性+重力)
function [t_g, TH, OM, AL, JK, TAU, XYZ] = sample_5th(T_segs, wp, num_seg, t_step, robot, dyn_robot, I_base)
    l_vec = dyn_robot.l;
    t_g=[]; TH=[]; OM=[]; AL=[]; JK=[]; TAU=[]; XYZ=[];
    current_t = 0;
    for seg = 1:num_seg
        dt = T_segs(seg);
        t_seq = 0:t_step:dt;
        n_pts = length(t_seq);
        if seg < num_seg, n_pts = n_pts - 1; end
        for idx = 1:n_pts
            t = t_seq(idx);
            t_g(end+1) = current_t + t;
            th_t = zeros(1,4); om_t = zeros(1,4); al_t = zeros(1,4); jk_t = zeros(1,4);
            for j = 1:4
                [th_t(j), om_t(j), al_t(j), jk_t(j)] = traj_5th_order(t, dt, ...
                    wp(seg).theta(j), wp(seg).omega(j), wp(seg).alpha(j), ...
                    wp(seg+1).theta(j), wp(seg+1).omega(j), wp(seg+1).alpha(j));
            end
            TH(end+1,:) = th_t; OM(end+1,:) = om_t; AL(end+1,:) = al_t; JK(end+1,:) = jk_t;
            [XT,YT,ZT] = FK_deicing(th_t(1), th_t(2), th_t(3), th_t(4), robot);
            XYZ(end+1,:) = [XT,YT,ZT];
            [tau_row, ~] = compute_full_torque(th_t, om_t, al_t, l_vec, dyn_robot, I_base);
            TAU(end+1,:) = tau_row;
        end
        current_t = current_t + dt;
    end
end

% 辅助函数: 采样三次多项式轨迹 + 完整标称力矩
function [t_g, TH, OM, AL, JK, TAU, XYZ] = sample_3rd(T_segs, ja, om_all, num_seg, t_step, robot, dyn_robot, I_base)
    l_vec = dyn_robot.l;
    t_g=[]; TH=[]; OM=[]; AL=[]; JK=[]; TAU=[]; XYZ=[];
    current_t = 0;
    for seg = 1:num_seg
        dt = T_segs(seg);
        t_seq = 0:t_step:dt;
        n_pts = length(t_seq);
        if seg < num_seg, n_pts = n_pts - 1; end
        for idx = 1:n_pts
            t = t_seq(idx);
            t_g(end+1) = current_t + t;
            th_t = zeros(1,4); om_t = zeros(1,4); al_t = zeros(1,4); jk_t = zeros(1,4);
            for j = 1:4
                [th_t(j), om_t(j), al_t(j), jk_t(j)] = traj_3rd_order(t, dt, ...
                    ja(seg,j), om_all(seg,j), ja(seg+1,j), om_all(seg+1,j));
            end
            TH(end+1,:) = th_t; OM(end+1,:) = om_t; AL(end+1,:) = al_t; JK(end+1,:) = jk_t;
            [XT,YT,ZT] = FK_deicing(th_t(1), th_t(2), th_t(3), th_t(4), robot);
            XYZ(end+1,:) = [XT,YT,ZT];
            [tau_row, ~] = compute_full_torque(th_t, om_t, al_t, l_vec, dyn_robot, I_base);
            TAU(end+1,:) = tau_row;
        end
        current_t = current_t + dt;
    end
end

% 辅助函数: 计算完整标称力矩 tau = M*ddq + G (与 compute_torques_along.m 一致)
function [tau_row, tau_grav_row] = compute_full_torque(th_active, om_active, al_active, l_vec, dyn_robot, I_base)
    th1 = th_active(2); th4 = th_active(3); th5 = th_active(4);
    P_val = l_vec(5)*cos(th5) + l_vec(4)*cos(th4) - l_vec(1)*cos(th1);
    Q_val = l_vec(5)*sin(th5) + l_vec(4)*sin(th4) - l_vec(1)*sin(th1);
    U_val = P_val^2 + Q_val^2;
    dAC = sqrt(U_val);
    val2 = max(min((U_val+l_vec(2)^2-l_vec(3)^2)/(2*l_vec(2)*dAC), 1), -1);
    val3 = max(min((l_vec(2)^2-U_val-l_vec(3)^2)/(2*l_vec(3)*dAC), 1), -1);
    th2 = atan2(Q_val, P_val) + acos(val2);
    th3 = atan2(Q_val, P_val) + acos(val3);
    theta_full = [th1, th2, th3, th4, th5];
    partials = calc_jacobian_partials(theta_full, dyn_robot);
    [J_mat, G_torque] = dynamics_planar(theta_full, partials, dyn_robot);
    tau_0 = dynamics_base(theta_full, [om_active(2), om_active(3), om_active(4)], ...
                          om_active(1), al_active(1), partials, dyn_robot, I_base);
    q_dd_planar = [al_active(2); al_active(3); al_active(4)];
    tau_planar = J_mat * q_dd_planar + G_torque;
    tau_row = [tau_0, tau_planar(1), tau_planar(2), tau_planar(3)];
    tau_grav_row = [0, G_torque(1), G_torque(2), G_torque(3)];
end

fprintf('\n--- 采样轨迹数据 ---\n');
[t1, TH1, OM1, AL1, JK1, TAU1, XYZ1] = sample_5th(T_opt, wp1, num_segments, t_step, robot, dyn_robot, motor_params.I_base);
[t2, TH2, OM2, AL2, JK2, TAU2, XYZ2] = sample_5th(T_uni, wp2, num_segments, t_step, robot, dyn_robot, motor_params.I_base);
[t3, TH3, OM3, AL3, JK3, TAU3, XYZ3] = sample_5th(T_conv, wp3, num_segments, t_step, robot, dyn_robot, motor_params.I_base);
[t4, TH4, OM4, AL4, JK4, TAU4, XYZ4] = sample_3rd(T_3rd, joint_angles, omega4, num_segments, t_step, robot, dyn_robot, motor_params.I_base);

fprintf('采样完成: M1=%d, M2=%d, M3=%d, M4=%d 个点\n', length(t1), length(t2), length(t3), length(t4));

%% ===================== 6. 打印数据统计 =====================
fprintf('\n========== 时间分配对比 ==========\n');
fprintf('%-25s  dt1     dt2     dt3     dt4    Total\n', '方法');
fprintf('%-25s  %.3f   %.3f   %.3f   %.3f   %.3f\n', '五次Jerk最优(脆弱度)', T_opt);
fprintf('%-25s  %.3f   %.3f   %.3f   %.3f   %.3f\n', '五次Jerk最优(均匀)', T_uni);
fprintf('%-25s  %.3f   %.3f   %.3f   %.3f   %.3f\n', '普通五次多项式', T_conv);
fprintf('%-25s  %.3f   %.3f   %.3f   %.3f   %.3f\n', '三次Jerk最优', T_3rd);

fprintf('\n========== Jerk 峰值对比 (rad/s³) ==========\n');
fprintf('%-25s  %8s %8s %8s %8s\n', '方法', 'θ₀', 'θ₁', 'θ₄', 'θ₅');
fprintf('%-25s  %8.3f %8.3f %8.3f %8.3f\n', '五次Jerk最优(脆弱度)', max(abs(JK1(:,1))), max(abs(JK1(:,2))), max(abs(JK1(:,3))), max(abs(JK1(:,4))));
fprintf('%-25s  %8.3f %8.3f %8.3f %8.3f\n', '五次Jerk最优(均匀)', max(abs(JK2(:,1))), max(abs(JK2(:,2))), max(abs(JK2(:,3))), max(abs(JK2(:,4))));
fprintf('%-25s  %8.3f %8.3f %8.3f %8.3f\n', '普通五次多项式', max(abs(JK3(:,1))), max(abs(JK3(:,2))), max(abs(JK3(:,3))), max(abs(JK3(:,4))));
fprintf('%-25s  %8.3f %8.3f %8.3f %8.3f\n', '三次Jerk最优', max(abs(JK4(:,1))), max(abs(JK4(:,2))), max(abs(JK4(:,3))), max(abs(JK4(:,4))));

fprintf('\n========== 加速度峰值对比 (rad/s²) ==========\n');
fprintf('%-25s  %8s %8s %8s %8s\n', '方法', 'θ₀', 'θ₁', 'θ₄', 'θ₅');
fprintf('%-25s  %8.3f %8.3f %8.3f %8.3f\n', '五次Jerk最优(脆弱度)', max(abs(AL1(:,1))), max(abs(AL1(:,2))), max(abs(AL1(:,3))), max(abs(AL1(:,4))));
fprintf('%-25s  %8.3f %8.3f %8.3f %8.3f\n', '五次Jerk最优(均匀)', max(abs(AL2(:,1))), max(abs(AL2(:,2))), max(abs(AL2(:,3))), max(abs(AL2(:,4))));
fprintf('%-25s  %8.3f %8.3f %8.3f %8.3f\n', '普通五次多项式', max(abs(AL3(:,1))), max(abs(AL3(:,2))), max(abs(AL3(:,3))), max(abs(AL3(:,4))));
fprintf('%-25s  %8.3f %8.3f %8.3f %8.3f\n', '三次Jerk最优', max(abs(AL4(:,1))), max(abs(AL4(:,2))), max(abs(AL4(:,3))), max(abs(AL4(:,4))));

fprintf('\n========== 标称力矩峰值对比 (N·m) ==========\n');
fprintf('%-25s  %8s %8s %8s %8s\n', '方法', 'τ₀', 'τ₁', 'τ₄', 'τ₅');
fprintf('%-25s  %8.3f %8.3f %8.3f %8.3f\n', '五次Jerk最优(脆弱度)', max(abs(TAU1(:,1))), max(abs(TAU1(:,2))), max(abs(TAU1(:,3))), max(abs(TAU1(:,4))));
fprintf('%-25s  %8.3f %8.3f %8.3f %8.3f\n', '五次Jerk最优(均匀)', max(abs(TAU2(:,1))), max(abs(TAU2(:,2))), max(abs(TAU2(:,3))), max(abs(TAU2(:,4))));
fprintf('%-25s  %8.3f %8.3f %8.3f %8.3f\n', '普通五次多项式', max(abs(TAU3(:,1))), max(abs(TAU3(:,2))), max(abs(TAU3(:,3))), max(abs(TAU3(:,4))));
fprintf('%-25s  %8.3f %8.3f %8.3f %8.3f\n', '三次Jerk最优', max(abs(TAU4(:,1))), max(abs(TAU4(:,2))), max(abs(TAU4(:,3))), max(abs(TAU4(:,4))));

%% ===================== 7. 论文级图表绘制 =====================
fig_dir = 'paper_figs';
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end

set(0, 'DefaultAxesFontName', 'SimSun');
set(0, 'DefaultAxesFontSize', 14);
set(0, 'DefaultTextFontName', 'SimSun');
set(0, 'DefaultTextFontSize', 14);
set(0, 'DefaultLegendFontName', 'SimSun');
set(0, 'DefaultLegendFontSize', 14);

joint_labels = {'\theta_0 (基座)', '\theta_1 (关节O_1)', '\theta_4 (关节D)', '\theta_5 (关节O_5)'};
method_names = {'五次Jerk最优(脆弱度加权)', '五次Jerk最优(均匀加权)', '普通五次多项式', '三次Jerk最优'};
colors_m = {[0.0 0.45 0.74], [0.0 0.62 0.45], [0.80 0.33 0.00], [0.64 0.08 0.18]};
lstyles = {'-', '-.', '--', ':'};
lwidths = [2.0, 1.5, 1.5, 1.8];

t_wp_lines = [0, cumsum(T_opt)];
save_both_dir = fig_dir;

% ========== 图F1: 关节加速度对比 ==========
fig1 = figure('Name', '关节加速度', 'Position', [50,50,1000,800], 'Color', 'w');
for j = 1:4
    subplot(4,1,j); hold on; grid on; box on;
    plot(t1, AL1(:,j), lstyles{1}, 'Color', colors_m{1}, 'LineWidth', lwidths(1));
    plot(t2, AL2(:,j), lstyles{2}, 'Color', colors_m{2}, 'LineWidth', lwidths(2));
    plot(t3, AL3(:,j), lstyles{3}, 'Color', colors_m{3}, 'LineWidth', lwidths(3));
    plot(t4, AL4(:,j), lstyles{4}, 'Color', colors_m{4}, 'LineWidth', lwidths(4));
    for kk = 1:length(t_wp_lines), xline(t_wp_lines(kk), ':', 'Color', [0.7 0.7 0.7]); end
    ylabel([joint_labels{j}, ' (rad/s^2)']);
    if j == 1, title('关节角加速度对比'); end
    if j == 4, xlabel('时间 t (s)'); end
    if j == 1, legend(method_names, 'Orientation', 'horizontal', 'Location', 'northoutside', 'FontSize', 12); end
end
savefig(fig1, fullfile(save_both_dir, 'fig_acceleration.fig'));
exportgraphics(fig1, fullfile(save_both_dir, 'fig_acceleration.png'), 'Resolution', 300);

% ========== 图F2: 关节Jerk对比 ==========
fig2 = figure('Name', '关节Jerk', 'Position', [50,50,1000,800], 'Color', 'w');
for j = 1:4
    subplot(4,1,j); hold on; grid on; box on;
    plot(t1, JK1(:,j), lstyles{1}, 'Color', colors_m{1}, 'LineWidth', lwidths(1));
    plot(t2, JK2(:,j), lstyles{2}, 'Color', colors_m{2}, 'LineWidth', lwidths(2));
    plot(t3, JK3(:,j), lstyles{3}, 'Color', colors_m{3}, 'LineWidth', lwidths(3));
    plot(t4, JK4(:,j), lstyles{4}, 'Color', colors_m{4}, 'LineWidth', lwidths(4));
    for kk = 1:length(t_wp_lines), xline(t_wp_lines(kk), ':', 'Color', [0.7 0.7 0.7]); end
    ylabel([joint_labels{j}, ' (rad/s^3)']);
    if j == 1, title('关节加加速度(Jerk)对比'); end
    if j == 4, xlabel('时间 t (s)'); end
    if j == 1, legend(method_names, 'Orientation', 'horizontal', 'Location', 'northoutside', 'FontSize', 12); end
end
savefig(fig2, fullfile(save_both_dir, 'fig_jerk.fig'));
exportgraphics(fig2, fullfile(save_both_dir, 'fig_jerk.png'), 'Resolution', 300);

% ========== 图F3: 标称驱动力矩对比（无扰动） ==========
fig3 = figure('Name', '标称力矩', 'Position', [50,50,1000,800], 'Color', 'w');
tau_labels = {'\tau_0 (基座)', '\tau_1 (关节O_1)', '\tau_4 (关节D)', '\tau_5 (关节O_5)'};
for j = 1:4
    subplot(4,1,j); hold on; grid on; box on;
    plot(t1, TAU1(:,j), lstyles{1}, 'Color', colors_m{1}, 'LineWidth', lwidths(1));
    plot(t2, TAU2(:,j), lstyles{2}, 'Color', colors_m{2}, 'LineWidth', lwidths(2));
    plot(t3, TAU3(:,j), lstyles{3}, 'Color', colors_m{3}, 'LineWidth', lwidths(3));
    plot(t4, TAU4(:,j), lstyles{4}, 'Color', colors_m{4}, 'LineWidth', lwidths(4));
    for kk = 1:length(t_wp_lines), xline(t_wp_lines(kk), ':', 'Color', [0.7 0.7 0.7]); end
    ylabel([tau_labels{j}, ' (N\cdotm)']);
    if j == 1, title('标称驱动力矩对比 (无外部扰动)'); end
    if j == 4, xlabel('时间 t (s)'); end
    if j == 1, legend(method_names, 'Orientation', 'horizontal', 'Location', 'northoutside', 'FontSize', 12); end
end
savefig(fig3, fullfile(save_both_dir, 'fig_torque_nominal.fig'));
exportgraphics(fig3, fullfile(save_both_dir, 'fig_torque_nominal.png'), 'Resolution', 300);

% ========== 图F4: 力矩变化率 dτ/dt (中心差分, 更平滑) ==========
fig4 = figure('Name', '力矩变化率', 'Position', [50,50,1000,800], 'Color', 'w');
cdiff = @(TAU_in, dt) [diff(TAU_in(1:2,:))/dt; (TAU_in(3:end,:)-TAU_in(1:end-2,:))/(2*dt); diff(TAU_in(end-1:end,:))/dt];
dTAU1 = cdiff(TAU1, t_step); dTAU2 = cdiff(TAU2, t_step);
dTAU3 = cdiff(TAU3, t_step); dTAU4 = cdiff(TAU4, t_step);
for j = 1:4
    subplot(4,1,j); hold on; grid on; box on;
    plot(t1, dTAU1(:,j), lstyles{1}, 'Color', colors_m{1}, 'LineWidth', lwidths(1));
    plot(t2, dTAU2(:,j), lstyles{2}, 'Color', colors_m{2}, 'LineWidth', lwidths(2));
    plot(t3, dTAU3(:,j), lstyles{3}, 'Color', colors_m{3}, 'LineWidth', lwidths(3));
    plot(t4, dTAU4(:,j), lstyles{4}, 'Color', colors_m{4}, 'LineWidth', lwidths(4));
    for kk = 1:length(t_wp_lines), xline(t_wp_lines(kk), ':', 'Color', [0.7 0.7 0.7]); end
    ylabel(['d', tau_labels{j}, '/dt (N\cdotm/s)']);
    if j == 1, title('驱动力矩变化率 d\tau/dt 对比'); end
    if j == 4, xlabel('时间 t (s)'); end
    if j == 1, legend(method_names, 'Orientation', 'horizontal', 'Location', 'northoutside', 'FontSize', 12); end
end
savefig(fig4, fullfile(save_both_dir, 'fig_torque_rate.fig'));
exportgraphics(fig4, fullfile(save_both_dir, 'fig_torque_rate.png'), 'Resolution', 300);

% ========== 图F5: 末端三维轨迹 ==========
fig5 = figure('Name', '末端轨迹', 'Position', [100,100,800,650], 'Color', 'w');
ice_center = [1.35, 0, 1.80];
theta_cyl = linspace(0,2*pi,80);
z_lo = 1.70; z_hi = 1.90;
[TH_cyl, Z_cyl] = meshgrid(theta_cyl, linspace(z_lo,z_hi,2));
X_cyl = ice_center(1) + R_safe*cos(TH_cyl);
Y_cyl = ice_center(2) + R_safe*sin(TH_cyl);
surf(X_cyl, Y_cyl, Z_cyl, 'FaceColor', [1 0.85 0.85], 'FaceAlpha', 0.3, 'EdgeColor', [0.8 0.3 0.3], 'EdgeAlpha', 0.15); hold on;
plot3(ice_center(1)+R_safe*cos(theta_cyl), ice_center(2)+R_safe*sin(theta_cyl), ice_center(3)*ones(size(theta_cyl)), '-', 'Color', [0.8 0.2 0.2], 'LineWidth', 1.5);
plot3(ice_center(1), ice_center(2), ice_center(3), 'r+', 'MarkerSize', 12, 'LineWidth', 2);
h1 = plot3(XYZ1(:,1), XYZ1(:,2), XYZ1(:,3), lstyles{1}, 'Color', colors_m{1}, 'LineWidth', 2.5);
h2 = plot3(XYZ2(:,1), XYZ2(:,2), XYZ2(:,3), lstyles{2}, 'Color', colors_m{2}, 'LineWidth', 2.0);
h3 = plot3(XYZ3(:,1), XYZ3(:,2), XYZ3(:,3), lstyles{3}, 'Color', colors_m{3}, 'LineWidth', 2.0);
h4 = plot3(XYZ4(:,1), XYZ4(:,2), XYZ4(:,3), lstyles{4}, 'Color', colors_m{4}, 'LineWidth', 2.0);
for i = 1:num_waypoints
    plot3(P_W(i,1), P_W(i,2), P_W(i,3), 'ko', 'MarkerSize', 9, 'MarkerFaceColor', [0.2 0.8 0.2]);
    text(P_W(i,1), P_W(i,2), P_W(i,3)+0.015, sprintf('P_%d', i), 'FontSize', 14, 'FontName', 'SimSun');
end
grid on; axis equal; xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('末端轨迹对比 (含安全避让区域)');
legend([h1 h2 h3 h4], method_names, 'Location', 'best', 'FontSize', 12);
view(30, 25);
savefig(fig5, fullfile(save_both_dir, 'fig_trajectory_3d.fig'));
exportgraphics(fig5, fullfile(save_both_dir, 'fig_trajectory_3d.png'), 'Resolution', 300);

% ========== 图F6: 关节角速度对比 ==========
fig6 = figure('Name', '关节角速度', 'Position', [50,50,1000,800], 'Color', 'w');
for j = 1:4
    subplot(4,1,j); hold on; grid on; box on;
    plot(t1, OM1(:,j), lstyles{1}, 'Color', colors_m{1}, 'LineWidth', lwidths(1));
    plot(t2, OM2(:,j), lstyles{2}, 'Color', colors_m{2}, 'LineWidth', lwidths(2));
    plot(t3, OM3(:,j), lstyles{3}, 'Color', colors_m{3}, 'LineWidth', lwidths(3));
    plot(t4, OM4(:,j), lstyles{4}, 'Color', colors_m{4}, 'LineWidth', lwidths(4));
    for kk = 1:length(t_wp_lines), xline(t_wp_lines(kk), ':', 'Color', [0.7 0.7 0.7]); end
    ylabel([joint_labels{j}, ' (rad/s)']);
    if j == 1, title('关节角速度对比'); end
    if j == 4, xlabel('时间 t (s)'); end
    if j == 1, legend(method_names, 'Orientation', 'horizontal', 'Location', 'northoutside', 'FontSize', 12); end
end
savefig(fig6, fullfile(save_both_dir, 'fig_velocity.fig'));
exportgraphics(fig6, fullfile(save_both_dir, 'fig_velocity.png'), 'Resolution', 300);

% ========== 图F7: 关节力矩-角速度包络验证 ==========
% 电机参数 (KV100, @50V)
kv_ratio = 100 / 90;
tau_m_max = 5.2 / kv_ratio;
w_m_max = 471 * kv_ratio;
rpm_kv90 = [1557,1746,1920,2094,2244,2397,2548,2704,2870,3180,3469];
torque_kv90 = [0.97,1.20,1.45,1.74,2.00,2.27,2.57,2.92,3.29,4.05,4.90];
rpm_kv100 = rpm_kv90 * kv_ratio;
torque_kv100 = torque_kv90 / kv_ratio;
omega_m_data = rpm_kv100 * (2*pi/60);
pp_bnd = polyfit(omega_m_data(10:11), torque_kv100(10:11), 1);
w_m_corner = (tau_m_max - pp_bnd(2)) / pp_bnd(1);

i_base = 29; i_joint = 35; eff = 0.61;

% 基座+关节D 包络 (i=29): theta0, theta4
w_base_max = w_m_max/i_base;
tau_base_max = tau_m_max*i_base*eff;
w_base_corner = w_m_corner/i_base;
bw_base = [w_base_max, w_base_corner, -w_base_corner, -w_base_max, -w_base_corner, w_base_corner, w_base_max];
bt_base = [0, tau_base_max, tau_base_max, 0, -tau_base_max, -tau_base_max, 0];

% 关节O1+O5 包络 (i=35): theta1, theta5
w_jnt_max = w_m_max/i_joint;
tau_jnt_max = tau_m_max*i_joint*eff;
w_jnt_corner = w_m_corner/i_joint;
bw_jnt = [w_jnt_max, w_jnt_corner, -w_jnt_corner, -w_jnt_max, -w_jnt_corner, w_jnt_corner, w_jnt_max];
bt_jnt = [0, tau_jnt_max, tau_jnt_max, 0, -tau_jnt_max, -tau_jnt_max, 0];

% 提取四种方法的工作点 (omega, tau)
% 按关节分组: {theta0, theta4} 用基座包络, {theta1, theta5} 用关节包络
% 为减少散点密度，每隔5个采样取一个
ds = 5;
om_base_all = [OM1(1:ds:end,[1,3]); OM2(1:ds:end,[1,3]); OM3(1:ds:end,[1,3]); OM4(1:ds:end,[1,3])];
tau_base_all = [TAU1(1:ds:end,[1,3]); TAU2(1:ds:end,[1,3]); TAU3(1:ds:end,[1,3]); TAU4(1:ds:end,[1,3])];
om_jnt_all = [OM1(1:ds:end,[2,4]); OM2(1:ds:end,[2,4]); OM3(1:ds:end,[2,4]); OM4(1:ds:end,[2,4])];
tau_jnt_all = [TAU1(1:ds:end,[2,4]); TAU2(1:ds:end,[2,4]); TAU3(1:ds:end,[2,4]); TAU4(1:ds:end,[2,4])];

c_orange = [0.85 0.325 0.098];
c_blue = [0.0 0.447 0.741];

fig7 = figure('Name', '关节力矩-角速度包络', 'Position', [80,80,900,700], 'Color', 'w');
hold on; grid on; box on;

fill(bw_base, bt_base, c_orange, 'FaceAlpha', 0.08, 'EdgeColor', 'none', 'HandleVisibility', 'off');
fill(bw_jnt, bt_jnt, c_blue, 'FaceAlpha', 0.08, 'EdgeColor', 'none', 'HandleVisibility', 'off');
h_env1 = plot(bw_base, bt_base, '-', 'Color', c_orange, 'LineWidth', 2.5);
h_env2 = plot(bw_jnt, bt_jnt, '-', 'Color', c_blue, 'LineWidth', 2.5);

h_s1 = scatter(om_base_all(:), tau_base_all(:), 8, c_orange, 'filled', 'MarkerFaceAlpha', 0.4);
h_s2 = scatter(om_jnt_all(:), tau_jnt_all(:), 8, c_blue, 'filled', 'MarkerFaceAlpha', 0.4);

legend([h_env1, h_env2, h_s1, h_s2], ...
    {'基座/关节D 包络 (i=29)', '关节O_1/O_5 包络 (i=35)', ...
     '\theta_0, \theta_4 工作点', '\theta_1, \theta_5 工作点'}, ...
    'Location', 'northeast', 'FontSize', 12);

xlabel('关节角速度 (rad/s)');
ylabel('关节力矩 (N\cdotm)');
title('关节力矩-角速度包络验证');
ax = gca; ax.GridLineStyle = '-.'; ax.GridAlpha = 0.4; ax.LineWidth = 1.2;
axis([-2.5 2.5 -120 120]);
savefig(fig7, fullfile(save_both_dir, 'fig_torque_envelope.fig'));
exportgraphics(fig7, fullfile(save_both_dir, 'fig_torque_envelope.png'), 'Resolution', 300);

fprintf('\n=== 所有论文图表已保存至 %s/ 文件夹 (.fig + 300dpi PNG) ===\n', fig_dir);
fprintf('字体: 宋体(SimSun)  字号: 14\n');
fprintf('图表列表:\n');
fprintf('  fig_acceleration    (.fig + .png) - 关节加速度对比\n');
fprintf('  fig_jerk            (.fig + .png) - 关节Jerk对比\n');
fprintf('  fig_torque_nominal  (.fig + .png) - 标称驱动力矩对比\n');
fprintf('  fig_torque_rate     (.fig + .png) - 力矩变化率对比\n');
fprintf('  fig_trajectory_3d   (.fig + .png) - 末端三维轨迹对比\n');
fprintf('  fig_velocity        (.fig + .png) - 关节角速度对比\n');
fprintf('  fig_torque_envelope (.fig + .png) - 力矩-角速度包络验证\n');

function [c, ceq] = nonlcon_deicing(x, theta_waypoints, robot, R, num_joints)
    % 约束函数：计算不等式约束 c <= 0 和等式约束 ceq = 0
    % 输入:
    %   x: 优化变量向量，包含:
    %      x(1:4)  — 4段轨迹时间 [dt1, dt2, dt3, dt4]
    %      x(5:28) — 3个中间途径点的 omega 和 alpha
    %   theta_waypoints: 5×4 矩阵，5个途径点的关节角度
    %   robot: 机械臂物理参数
    %   R: 安全半径 (m)
    %   num_joints: 主动关节数 (4)

    T = x(1:4);
    mid_vars = x(5:end);

    num_segments = 4;
    num_mid = 3;

    % 重建完整的 waypoints 边界条件
    omega_all = zeros(5, num_joints);
    alpha_all = zeros(5, num_joints);
    for mid_idx = 1:num_mid
        base = (mid_idx - 1) * 2 * num_joints;
        omega_all(mid_idx + 1, :) = mid_vars(base + 1 : base + num_joints);
        alpha_all(mid_idx + 1, :) = mid_vars(base + num_joints + 1 : base + 2 * num_joints);
    end

    c = [];
    ceq = [];

    % ==========================================
    % 1. 空压机气量续航约束: sum(T) <= 10.8
    % ==========================================
    T_air = 10.8;
    c_air = sum(T) - T_air;

    % ==========================================
    % 2. 笛卡尔空间防碰撞约束
    % ==========================================
    num_samples = 20;
    max_collision_violation = 0;

    for k = 1:num_segments
        dt = T(k);
        TH_start = theta_waypoints(k, :);
        OM_start = omega_all(k, :);
        AL_start = alpha_all(k, :);
        TH_end   = theta_waypoints(k+1, :);
        OM_end   = omega_all(k+1, :);
        AL_end   = alpha_all(k+1, :);

        t_seq = linspace(0, dt, num_samples);
        for i = 1:num_samples
            t = t_seq(i);
            theta_current = zeros(1, num_joints);
            for joint_idx = 1:num_joints
                [theta_current(joint_idx), ~, ~, ~] = traj_5th_order(...
                    t, dt, ...
                    TH_start(joint_idx), OM_start(joint_idx), AL_start(joint_idx), ...
                    TH_end(joint_idx), OM_end(joint_idx), AL_end(joint_idx));
            end

            [XT, YT, ~] = FK_deicing(theta_current(1), theta_current(2), ...
                                       theta_current(3), theta_current(4), robot);
                      
            if isnan(XT)
                violation = 1e6; 
            else
                radial_dist = sqrt(XT^2 + YT^2);
                violation = R - radial_dist;
            end
            
            if violation > max_collision_violation
                max_collision_violation = violation;
            end
        end
    end

    % ==========================================
    % 3. Jerk 连续性等式约束
    %    在每个中间途径点处，前一段末尾的 Jerk = 后一段起始的 Jerk
    %    3个中间点 × 4个关节 = 12 个等式约束
    % ==========================================
    jerk_ceq = zeros(num_mid * num_joints, 1);

    for mid_idx = 1:num_mid
        k = mid_idx; % 前一段的编号
        dt_prev = T(k);
        dt_next = T(k + 1);

        TH_prev_start = theta_waypoints(k, :);
        OM_prev_start = omega_all(k, :);
        AL_prev_start = alpha_all(k, :);
        TH_prev_end   = theta_waypoints(k+1, :);
        OM_prev_end   = omega_all(k+1, :);
        AL_prev_end   = alpha_all(k+1, :);

        TH_next_start = theta_waypoints(k+1, :);
        OM_next_start = omega_all(k+1, :);
        AL_next_start = alpha_all(k+1, :);
        TH_next_end   = theta_waypoints(k+2, :);
        OM_next_end   = omega_all(k+2, :);
        AL_next_end   = alpha_all(k+2, :);

        for j = 1:num_joints
            [~, ~, ~, jerk_prev_end] = traj_5th_order(...
                dt_prev, dt_prev, ...
                TH_prev_start(j), OM_prev_start(j), AL_prev_start(j), ...
                TH_prev_end(j), OM_prev_end(j), AL_prev_end(j));

            [~, ~, ~, jerk_next_start] = traj_5th_order(...
                0, dt_next, ...
                TH_next_start(j), OM_next_start(j), AL_next_start(j), ...
                TH_next_end(j), OM_next_end(j), AL_next_end(j));

            idx = (mid_idx - 1) * num_joints + j;
            jerk_ceq(idx) = jerk_prev_end - jerk_next_start;
        end
    end

    c = [c_air; max_collision_violation];
    ceq = jerk_ceq;
end

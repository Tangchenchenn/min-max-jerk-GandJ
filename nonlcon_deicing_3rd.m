function [c, ceq] = nonlcon_deicing_3rd(x, theta_waypoints, robot, R, num_joints)
    % 三次多项式轨迹的约束函数
    % 优化变量:
    %   x(1:4)  — 4段时间
    %   x(5:16) — 3个中间途径点的 omega

    T = x(1:4);
    mid_omega = x(5:end);

    num_segments = 4;
    num_mid = 3;

    omega_all = zeros(5, num_joints);
    for mid_idx = 1:num_mid
        base = (mid_idx - 1) * num_joints;
        omega_all(mid_idx + 1, :) = mid_omega(base + 1 : base + num_joints);
    end

    % ==========================================
    % 1. 气源约束: sum(T) <= 10.8
    % ==========================================
    T_air = 10.8;
    c_air = sum(T) - T_air;

    % ==========================================
    % 2. 碰撞约束
    % ==========================================
    num_samples = 20;
    max_collision_violation = 0;

    for k = 1:num_segments
        dt = T(k);
        TH_start = theta_waypoints(k, :);
        OM_start = omega_all(k, :);
        TH_end   = theta_waypoints(k+1, :);
        OM_end   = omega_all(k+1, :);

        t_seq = linspace(0, dt, num_samples);
        for i = 1:num_samples
            t = t_seq(i);
            theta_current = zeros(1, num_joints);
            for joint_idx = 1:num_joints
                [theta_current(joint_idx), ~, ~, ~] = traj_3rd_order(...
                    t, dt, ...
                    TH_start(joint_idx), OM_start(joint_idx), ...
                    TH_end(joint_idx), OM_end(joint_idx));
            end

            [XT, YT, ~] = FK_deicing(theta_current(1), theta_current(2), ...
                                       theta_current(3), theta_current(4), robot);
            radial_dist = sqrt(XT^2 + YT^2);
            violation = R - radial_dist;
            if violation > max_collision_violation
                max_collision_violation = violation;
            end
        end
    end

    % ==========================================
    % 3. 加速度连续性等式约束
    %    三次多项式的加速度: alpha(t) = 2*c2 + 6*c3*t
    %    在中间途径点处: 前一段末尾 alpha = 后一段起始 alpha
    %    3个中间点 × 4个关节 = 12 个等式约束
    % ==========================================
    alpha_ceq = zeros(num_mid * num_joints, 1);

    for mid_idx = 1:num_mid
        k = mid_idx;
        dt_prev = T(k);
        dt_next = T(k + 1);

        TH_prev_start = theta_waypoints(k, :);
        OM_prev_start = omega_all(k, :);
        TH_prev_end   = theta_waypoints(k+1, :);
        OM_prev_end   = omega_all(k+1, :);

        TH_next_start = theta_waypoints(k+1, :);
        OM_next_start = omega_all(k+1, :);
        TH_next_end   = theta_waypoints(k+2, :);
        OM_next_end   = omega_all(k+2, :);

        for j = 1:num_joints
            [~, ~, alpha_prev_end, ~] = traj_3rd_order(...
                dt_prev, dt_prev, ...
                TH_prev_start(j), OM_prev_start(j), ...
                TH_prev_end(j), OM_prev_end(j));

            [~, ~, alpha_next_start, ~] = traj_3rd_order(...
                0, dt_next, ...
                TH_next_start(j), OM_next_start(j), ...
                TH_next_end(j), OM_next_end(j));

            idx = (mid_idx - 1) * num_joints + j;
            alpha_ceq(idx) = alpha_prev_end - alpha_next_start;
        end
    end

    c = [c_air; max_collision_violation];
    ceq = alpha_ceq;
end

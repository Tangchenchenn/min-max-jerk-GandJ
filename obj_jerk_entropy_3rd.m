function Fp = obj_jerk_entropy_3rd(x, theta_waypoints, w, p, num_joints)
    % 三次多项式 Jerk 最优目标函数（极大熵平滑）
    % 优化变量:
    %   x(1:4)  — 4段时间 [dt1, dt2, dt3, dt4]
    %   x(5:16) — 3个中间途径点的 omega (每点 4 关节)

    T = x(1:4);
    mid_omega = x(5:end);

    num_segments = 4;
    num_mid = 3;

    omega_all = zeros(5, num_joints);
    for mid_idx = 1:num_mid
        base = (mid_idx - 1) * num_joints;
        omega_all(mid_idx + 1, :) = mid_omega(base + 1 : base + num_joints);
    end

    num_samples = 20;
    total_elements = num_segments * num_samples * num_joints;
    x_m_all = zeros(1, total_elements);
    idx_counter = 1;

    for k = 1:num_segments
        dt = T(k);
        TH_start = theta_waypoints(k, :);
        OM_start = omega_all(k, :);
        TH_end   = theta_waypoints(k+1, :);
        OM_end   = omega_all(k+1, :);

        t_seq = linspace(0, dt, num_samples);

        for i = 1:num_samples
            t = t_seq(i);
            for joint_idx = 1:num_joints
                [~, ~, ~, jerk_val] = traj_3rd_order(...
                    t, dt, ...
                    TH_start(joint_idx), OM_start(joint_idx), ...
                    TH_end(joint_idx), OM_end(joint_idx));

                x_m = w(joint_idx) * jerk_val^2;
                x_m_all(idx_counter) = x_m;
                idx_counter = idx_counter + 1;
            end
        end
    end

    max_x = max(x_m_all);
    Fp = max_x + (1/p) * log( sum( exp( p * (x_m_all - max_x) ) ) );
end

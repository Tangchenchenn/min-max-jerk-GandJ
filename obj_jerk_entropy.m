% function Fp = obj_jerk_entropy(x, theta_waypoints, w, p, num_joints)
%     % 极大熵平滑处理的极小极大化 Jerk 目标函数
%     % 输入:
%     %   x: 优化变量向量，包含:
%     %      x(1:4)  — 4段轨迹时间 [dt1, dt2, dt3, dt4]
%     %      x(5:28) — 3个中间途径点的 omega 和 alpha (每点 2*4=8 个变量)
%     %   theta_waypoints: 5×4 矩阵，5个途径点的关节角度（由逆运动学确定，固定不变）
%     %   w: 1x4 向量，4个主动关节的抗冲击脆弱度归一化权重
%     %   p: 极大熵平滑系数
%     %   num_joints: 主动关节数 (4)
% 
%     T = x(1:4);
%     mid_vars = x(5:end);
% 
%     num_segments = 4;
%     num_mid = 3; % 中间途径点数量 (P2, P3, P4)
%     num_samples = 20;
% 
%     % 重建完整的 waypoints 边界条件
%     omega_all = zeros(5, num_joints);
%     alpha_all = zeros(5, num_joints);
%     % 起点 P1 和终点 P5 速度/加速度为零
%     for mid_idx = 1:num_mid
%         base = (mid_idx - 1) * 2 * num_joints;
%         omega_all(mid_idx + 1, :) = mid_vars(base + 1 : base + num_joints);
%         alpha_all(mid_idx + 1, :) = mid_vars(base + num_joints + 1 : base + 2 * num_joints);
%     end
% 
%     x_m_all = [];
% 
%     for k = 1:num_segments
%         dt = T(k);
% 
%         TH_start = theta_waypoints(k, :);
%         OM_start = omega_all(k, :);
%         AL_start = alpha_all(k, :);
%         TH_end   = theta_waypoints(k+1, :);
%         OM_end   = omega_all(k+1, :);
%         AL_end   = alpha_all(k+1, :);
% 
%         t_seq = linspace(0, dt, num_samples);
% 
%         for i = 1:num_samples
%             t = t_seq(i);
%             for joint_idx = 1:num_joints
%                 [~, ~, ~, jerk_val] = traj_5th_order(...
%                     t, dt, ...
%                     TH_start(joint_idx), OM_start(joint_idx), AL_start(joint_idx), ...
%                     TH_end(joint_idx), OM_end(joint_idx), AL_end(joint_idx));
% 
%                 x_m = w(joint_idx) * abs(jerk_val);
%                 x_m_all = [x_m_all, x_m];
%             end
%         end
%     end
% 
%     max_x = max(x_m_all);
%     Fp = max_x + (1/p) * log( sum( exp( p * (x_m_all - max_x) ) ) );
% end
function Fp = obj_jerk_entropy(x, theta_waypoints, w, p, num_joints)
    % 极大熵平滑处理的极小极大化 Jerk 目标函数
    % 输入:
    %   x: 优化变量向量，包含:
    %      x(1:4)  — 4段轨迹时间 [dt1, dt2, dt3, dt4]
    %      x(5:28) — 3个中间途径点的 omega 和 alpha (每点 2*4=8 个变量)
    %   theta_waypoints: 5×4 矩阵，5个途径点的关节角度（由逆运动学确定，固定不变）
    %   w: 1x4 向量，4个主动关节的抗冲击脆弱度归一化权重
    %   p: 极大熵平滑系数
    %   num_joints: 主动关节数 (4)

    T = x(1:4);
    mid_vars = x(5:end);

    num_segments = 4;
    num_mid = 3; % 中间途径点数量 (P2, P3, P4)
    num_samples = 20;

    % 重建完整的 waypoints 边界条件
    omega_all = zeros(5, num_joints);
    alpha_all = zeros(5, num_joints);
    % 起点 P1 和终点 P5 速度/加速度为零
    for mid_idx = 1:num_mid
        base = (mid_idx - 1) * 2 * num_joints;
        omega_all(mid_idx + 1, :) = mid_vars(base + 1 : base + num_joints);
        alpha_all(mid_idx + 1, :) = mid_vars(base + num_joints + 1 : base + 2 * num_joints);
    end

    % 【修改点】：预分配内存，避免动态扩容，大幅提升 fmincon 求解速度
    total_elements = num_segments * num_samples * num_joints;
    x_m_all = zeros(1, total_elements);
    idx_counter = 1;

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
            for joint_idx = 1:num_joints
                [~, ~, ~, jerk_val] = traj_5th_order(...
                    t, dt, ...
                    TH_start(joint_idx), OM_start(joint_idx), AL_start(joint_idx), ...
                    TH_end(joint_idx), OM_end(joint_idx), AL_end(joint_idx));

                x_m = w(joint_idx) * jerk_val^2;
                
                % 直接按预先分配好的索引赋值
                x_m_all(idx_counter) = x_m;
                idx_counter = idx_counter + 1;
            end
        end
    end

    max_x = max(x_m_all);
    Fp = max_x + (1/p) * log( sum( exp( p * (x_m_all - max_x) ) ) );
end
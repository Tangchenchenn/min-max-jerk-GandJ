%% 对比：沿轨迹脆弱度权重 vs 均匀权重，看 θ₁ 的 Jerk 有何变化
run('main.m');

fprintf('\n');
fprintf('======== 沿轨迹脆弱度加权的结果 ========\n');
fprintf('w = [%.4f, %.4f, %.4f, %.4f]\n', w);
fprintf('Jerk 峰值: θ₀=%.4f, θ₁=%.4f, θ₄=%.4f, θ₅=%.4f\n', ...
    max(abs(JK_all(:,1))), max(abs(JK_all(:,2))), max(abs(JK_all(:,3))), max(abs(JK_all(:,4))));
fprintf('时间分配: [%.3f, %.3f, %.3f, %.3f]\n', T_opt);

%% 用均匀权重重新优化
w_uniform = [1, 1, 1, 1];
objective_uniform = @(x) obj_jerk_entropy(x, joint_angles, w_uniform, p, num_active_joints);

fprintf('\n--- 用均匀权重 w=[1,1,1,1] 重新优化 ---\n');
[x_uni, ~, ~, output_uni] = fmincon(objective_uniform, x0, A_lin, b_lin, [], [], lb, ub, nonlcon, options);
T_uni = x_uni(1:4);
mid_uni = x_uni(5:end);

omega_uni = zeros(num_waypoints, num_active_joints);
alpha_uni = zeros(num_waypoints, num_active_joints);
for mid_idx = 1:num_mid
    base2 = (mid_idx - 1) * 2 * num_active_joints;
    omega_uni(mid_idx + 1, :) = mid_uni(base2 + 1 : base2 + num_active_joints);
    alpha_uni(mid_idx + 1, :) = mid_uni(base2 + num_active_joints + 1 : base2 + 2 * num_active_joints);
end

wp_uni(num_waypoints) = struct('theta', [], 'omega', [], 'alpha', []);
for i = 1:num_waypoints
    wp_uni(i).theta = joint_angles(i, :);
    wp_uni(i).omega = omega_uni(i, :);
    wp_uni(i).alpha = alpha_uni(i, :);
end

JK_uni = [];
current_t = 0;
for seg = 1:num_segments
    dt = T_uni(seg);
    t_seq = 0:0.02:dt;
    if t_seq(end) < dt, t_seq = [t_seq, dt]; end
    for ki = 1:length(t_seq)
        jk_t = zeros(1,4);
        for j = 1:4
            [~,~,~,jk_t(j)] = traj_5th_order(t_seq(ki), dt, ...
                wp_uni(seg).theta(j), wp_uni(seg).omega(j), wp_uni(seg).alpha(j), ...
                wp_uni(seg+1).theta(j), wp_uni(seg+1).omega(j), wp_uni(seg+1).alpha(j));
        end
        JK_uni(end+1,:) = jk_t;
    end
end

fprintf('\n======== 均匀权重 w=[1,1,1,1] 的结果 ========\n');
fprintf('时间分配: [%.3f, %.3f, %.3f, %.3f]\n', T_uni);
fprintf('Jerk 峰值: θ₀=%.4f, θ₁=%.4f, θ₄=%.4f, θ₅=%.4f\n', ...
    max(abs(JK_uni(:,1))), max(abs(JK_uni(:,2))), max(abs(JK_uni(:,3))), max(abs(JK_uni(:,4))));
fprintf('迭代次数: %d\n', output_uni.iterations);

fprintf('\n======== 对比 ========\n');
jk_vuln = [max(abs(JK_all(:,1))), max(abs(JK_all(:,2))), max(abs(JK_all(:,3))), max(abs(JK_all(:,4)))];
jk_uni  = [max(abs(JK_uni(:,1))), max(abs(JK_uni(:,2))), max(abs(JK_uni(:,3))), max(abs(JK_uni(:,4)))];
labels = {'theta0', 'theta1', 'theta4', 'theta5'};
fprintf('%-10s %12s %12s %12s\n', '关节', '脆弱度加权', '均匀加权', '差异');
for j = 1:4
    fprintf('%-10s %12.4f %12.4f %12.1f%%\n', labels{j}, jk_vuln(j), jk_uni(j), (jk_vuln(j)-jk_uni(j))/jk_uni(j)*100);
end

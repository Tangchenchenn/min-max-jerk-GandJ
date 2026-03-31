%% 深度分析五次Jerk最优的实际优化效果
run('main.m');

fprintf('\n\n');
fprintf('================================================================\n');
fprintf('     五次 Jerk 最优 vs 普通五次 深度对比分析\n');
fprintf('================================================================\n');

%% 1. 时间分配对比
fprintf('\n--- 1. 时间分配 ---\n');
fprintf('五次最优: [%.3f, %.3f, %.3f, %.3f]\n', T_opt);
fprintf('普通五次: [%.3f, %.3f, %.3f, %.3f]\n', T_conv);
fprintf('差异:     [%.4f, %.4f, %.4f, %.4f] s\n', T_opt - T_conv);
fprintf('相对差异: [%.2f%%, %.2f%%, %.2f%%, %.2f%%]\n', (T_opt-T_conv)./T_conv*100);

%% 2. 中间途径点边界条件对比
fprintf('\n--- 2. 中间途径点 omega 对比 (rad/s) ---\n');
joint_labels = {'theta0', 'theta1', 'theta4', 'theta5'};
for mid = 1:3
    fprintf('途径点 P%d:\n', mid+1);
    for j = 1:4
        fprintf('  %s: 最优=%.5f, 普通=%.5f, 差=%.5f\n', joint_labels{j}, ...
            waypoints(mid+1).omega(j), wp_conv(mid+1).omega(j), ...
            waypoints(mid+1).omega(j) - wp_conv(mid+1).omega(j));
    end
end

fprintf('\n--- 3. 中间途径点 alpha 对比 (rad/s^2) ---\n');
for mid = 1:3
    fprintf('途径点 P%d:\n', mid+1);
    for j = 1:4
        fprintf('  %s: 最优=%.5f, 普通=%.5f, 差=%.5f\n', joint_labels{j}, ...
            waypoints(mid+1).alpha(j), wp_conv(mid+1).alpha(j), ...
            waypoints(mid+1).alpha(j) - wp_conv(mid+1).alpha(j));
    end
end

%% 3. 加权Jerk分析: w_i * Jerk_i^2 峰值
fprintf('\n--- 4. 加权 Jerk^2 (w_i * Jerk_i^2) 峰值 ---\n');
fprintf('%-10s %15s %15s %15s\n', '关节', '五次最优', '普通五次', '三次最优');
for j = 1:4
    wj_opt  = w(j) * max(JK_all(:,j).^2);
    wj_conv = w(j) * max(JK_conv(:,j).^2);
    wj_3rd  = w(j) * max(JK_3rd(:,j).^2);
    fprintf('%-10s %15.6f %15.6f %15.6f\n', joint_labels{j}, wj_opt, wj_conv, wj_3rd);
end

%% 4. 全时域加权 Jerk^2 最大值 (即 max_t max_j w_j*Jerk_j^2)
fprintf('\n--- 5. 全时域 max(w_j * Jerk_j^2) ---\n');
wJk2_opt  = zeros(size(t_global));
wJk2_conv = zeros(size(t_global_conv));
wJk2_3rd  = zeros(size(t_global_3rd));
for ii = 1:length(t_global)
    wJk2_opt(ii) = max(w .* JK_all(ii,:).^2);
end
for ii = 1:length(t_global_conv)
    wJk2_conv(ii) = max(w .* JK_conv(ii,:).^2);
end
for ii = 1:length(t_global_3rd)
    wJk2_3rd(ii) = max(w .* JK_3rd(ii,:).^2);
end
fprintf('五次最优: max = %.6f, mean = %.6f\n', max(wJk2_opt), mean(wJk2_opt));
fprintf('普通五次: max = %.6f, mean = %.6f\n', max(wJk2_conv), mean(wJk2_conv));
fprintf('三次最优: max = %.6f, mean = %.6f\n', max(wJk2_3rd), mean(wJk2_3rd));

%% 5. 逐时刻的"最恶劣关节"分析
fprintf('\n--- 6. 五次最优中各关节成为"最大加权Jerk"的比例 ---\n');
cnt = zeros(1,4);
for ii = 1:length(t_global)
    vals = w .* JK_all(ii,:).^2;
    [~, idx] = max(vals);
    cnt(idx) = cnt(idx) + 1;
end
for j = 1:4
    fprintf('  %s: %.1f%%\n', joint_labels{j}, cnt(j)/length(t_global)*100);
end

fprintf('\n--- 7. 普通五次中各关节成为"最大加权Jerk"的比例 ---\n');
cnt2 = zeros(1,4);
for ii = 1:length(t_global_conv)
    vals = w .* JK_conv(ii,:).^2;
    [~, idx] = max(vals);
    cnt2(idx) = cnt2(idx) + 1;
end
for j = 1:4
    fprintf('  %s: %.1f%%\n', joint_labels{j}, cnt2(j)/length(t_global_conv)*100);
end

%% 6. 逐段 Jerk 峰值分析
fprintf('\n--- 8. 逐段 Jerk 峰值 ---\n');
T_cum_opt = [0, cumsum(T_opt)];
T_cum_conv = [0, cumsum(T_conv)];
for seg = 1:4
    fprintf('\n段 %d:\n', seg);
    idx_opt  = (t_global >= T_cum_opt(seg)) & (t_global <= T_cum_opt(seg+1));
    idx_conv = (t_global_conv >= T_cum_conv(seg)) & (t_global_conv <= T_cum_conv(seg+1));
    for j = 1:4
        pk_opt  = max(abs(JK_all(idx_opt, j)));
        pk_conv = max(abs(JK_conv(idx_conv, j)));
        change = (pk_opt - pk_conv) / pk_conv * 100;
        fprintf('  %s: 最优=%.4f, 普通=%.4f, 变化=%.1f%%\n', joint_labels{j}, pk_opt, pk_conv, change);
    end
end

%% 7. Fp 目标函数对比
fprintf('\n--- 9. Fp 目标函数 (极大熵平滑) ---\n');
Fp_opt  = zeros(size(t_global));
Fp_conv = zeros(size(t_global_conv));
for ii = 1:length(t_global)
    s = 0;
    for j = 1:4, s = s + exp(p * w(j) * JK_all(ii,j)^2); end
    Fp_opt(ii) = log(s) / p;
end
for ii = 1:length(t_global_conv)
    s = 0;
    for j = 1:4, s = s + exp(p * w(j) * JK_conv(ii,j)^2); end
    Fp_conv(ii) = log(s) / p;
end
fprintf('五次最优: peak=%.6f, mean=%.6f\n', max(Fp_opt), mean(Fp_opt));
fprintf('普通五次: peak=%.6f, mean=%.6f\n', max(Fp_conv), mean(Fp_conv));
fprintf('Fp 峰值降幅: %.1f%%\n', (1 - max(Fp_opt)/max(Fp_conv))*100);

%% 8. 真正的优势: Jerk 连续性
fprintf('\n--- 10. Jerk 连续性 (段交界跳变) ---\n');
fprintf('五次最优: 全部为零 (等式约束严格保证)\n');
fprintf('普通五次:\n');
for mid = 1:3
    fprintf('  途径点 %d: ', mid+1);
    for j = 1:4
        [~,~,~,jk_end_v] = traj_5th_order(T_conv(mid), T_conv(mid), ...
            wp_conv(mid).theta(j), wp_conv(mid).omega(j), wp_conv(mid).alpha(j), ...
            wp_conv(mid+1).theta(j), wp_conv(mid+1).omega(j), wp_conv(mid+1).alpha(j));
        [~,~,~,jk_start_v] = traj_5th_order(0, T_conv(mid+1), ...
            wp_conv(mid+1).theta(j), wp_conv(mid+1).omega(j), wp_conv(mid+1).alpha(j), ...
            wp_conv(mid+2).theta(j), wp_conv(mid+2).omega(j), wp_conv(mid+2).alpha(j));
        fprintf('%s=%.4f ', joint_labels{j}, abs(jk_start_v - jk_end_v));
    end
    fprintf('\n');
end

fprintf('\n================================================================\n');
fprintf('     分析完毕\n');
fprintf('================================================================\n');

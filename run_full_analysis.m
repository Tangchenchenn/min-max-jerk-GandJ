% run_full_analysis.m
% 在 main.m 运行完毕后执行，收集所有论文分析所需的数据
% 生成两张力矩图 + 打印完整统计

%% ===== Part 1: 力矩图 =====
run('plot_torque_and_gravity.m');

%% ===== Part 2: 完整数据统计 =====
joint_short = {'基座θ₀', '关节θ₁', '关节θ₄', '关节θ₅'};

fprintf('\n');
fprintf('================================================================\n');
fprintf('     完整轨迹规划仿真数据报告（供论文使用）\n');
fprintf('================================================================\n');

% --- 2.1 脆弱度 ---
fprintf('\n--- 1. 关节冲击脆弱度 ---\n');
fprintf('电机参数: τ_max = [%.1f, %.1f, %.1f, %.1f] Nm\n', motor_params.tau_max);
fprintf('归一化权重 w = [%.4f, %.4f, %.4f, %.4f]\n', w);

% --- 2.2 时间分配 ---
fprintf('\n--- 2. 最优时间分配 ---\n');
fprintf('五次Jerk最优: ');
for s = 1:length(T_opt), fprintf('dt%d=%.3fs  ', s, T_opt(s)); end
fprintf('(总 %.3fs)\n', sum(T_opt));

fprintf('普通五次:     ');
T_conv_vals = sum(T_opt)/4 * ones(1,4);
for s = 1:4, fprintf('dt%d=%.3fs  ', s, T_conv_vals(s)); end
fprintf('(总 %.3fs)\n', sum(T_conv_vals));

fprintf('三次Jerk最优: ');
for s = 1:length(T_3rd), fprintf('dt%d=%.3fs  ', s, T_3rd(s)); end
fprintf('(总 %.3fs)\n', sum(T_3rd));

% --- 2.3 角速度峰值 ---
fprintf('\n--- 3. 角速度峰值 (rad/s) ---\n');
fprintf('%-14s  %14s  %14s  %14s\n', '关节', '五次Jerk最优', '普通五次', '三次Jerk最优');
for j = 1:4
    fprintf('%-14s  %14.4f  %14.4f  %14.4f\n', joint_short{j}, ...
        max(abs(OM_all(:,j))), max(abs(OM_conv(:,j))), max(abs(OM_3rd(:,j))));
end

% --- 2.4 角加速度峰值 ---
fprintf('\n--- 4. 角加速度峰值 (rad/s²) ---\n');
fprintf('%-14s  %14s  %14s  %14s  %14s\n', '关节', '五次Jerk最优', '普通五次', '三次Jerk最优', '五次最优 vs 普通五次');
for j = 1:4
    v5 = max(abs(AL_all(:,j)));
    vc = max(abs(AL_conv(:,j)));
    v3 = max(abs(AL_3rd(:,j)));
    fprintf('%-14s  %14.4f  %14.4f  %14.4f  %14.1f%%\n', joint_short{j}, v5, vc, v3, (v5-vc)/vc*100);
end

% --- 2.5 Jerk 峰值 ---
fprintf('\n--- 5. Jerk 峰值 (rad/s³) ---\n');
fprintf('%-14s  %14s  %14s  %14s  %14s\n', '关节', '五次Jerk最优', '普通五次', '三次Jerk最优', '五次最优 vs 普通五次');
for j = 1:4
    v5 = max(abs(JK_all(:,j)));
    vc = max(abs(JK_conv(:,j)));
    v3 = max(abs(JK_3rd(:,j)));
    fprintf('%-14s  %14.4f  %14.4f  %14.4f  %14.1f%%\n', joint_short{j}, v5, vc, v3, (v5-vc)/vc*100);
end

% --- 2.6 Jerk RMS ---
fprintf('\n--- 6. Jerk RMS (rad/s³) ---\n');
fprintf('%-14s  %14s  %14s  %14s  %14s\n', '关节', '五次Jerk最优', '普通五次', '三次Jerk最优', '五次最优 vs 普通五次');
for j = 1:4
    v5 = rms(JK_all(:,j));
    vc = rms(JK_conv(:,j));
    v3 = rms(JK_3rd(:,j));
    fprintf('%-14s  %14.4f  %14.4f  %14.4f  %14.1f%%\n', joint_short{j}, v5, vc, v3, (v5-vc)/vc*100);
end

% --- 2.7 Jerk 段交界跳变 ---
fprintf('\n--- 7. Jerk 段交界最大跳变量 (rad/s³) ---\n');
fprintf('%-14s  %14s  %14s  %14s\n', '关节', '五次Jerk最优', '普通五次', '三次Jerk最优');

t_wp5 = [0, cumsum(T_opt)];
t_wpc = [0, cumsum(T_conv_vals)];
t_wp3 = [0, cumsum(T_3rd)];

for j = 1:4
    jump5 = 0; jumpc = 0; jump3 = 0;
    for mid = 2:4
        % 五次最优
        idx_L = find(t_global <= t_wp5(mid), 1, 'last');
        idx_R = find(t_global >= t_wp5(mid), 1, 'first');
        if ~isempty(idx_L) && ~isempty(idx_R)
            jump5 = max(jump5, abs(JK_all(idx_R, j) - JK_all(idx_L, j)));
        end
        % 普通五次
        idx_L = find(t_global_conv <= t_wpc(mid), 1, 'last');
        idx_R = find(t_global_conv >= t_wpc(mid), 1, 'first');
        if ~isempty(idx_L) && ~isempty(idx_R)
            jumpc = max(jumpc, abs(JK_conv(idx_R, j) - JK_conv(idx_L, j)));
        end
        % 三次最优
        idx_L = find(t_global_3rd <= t_wp3(mid), 1, 'last');
        idx_R = find(t_global_3rd >= t_wp3(mid), 1, 'first');
        if ~isempty(idx_L) && ~isempty(idx_R)
            jump3 = max(jump3, abs(JK_3rd(idx_R, j) - JK_3rd(idx_L, j)));
        end
    end
    fprintf('%-14s  %14.4f  %14.4f  %14.4f\n', joint_short{j}, jump5, jumpc, jump3);
end

% --- 2.8 加速度段交界跳变 ---
fprintf('\n--- 8. 角加速度段交界最大跳变量 (rad/s²) ---\n');
fprintf('%-14s  %14s  %14s  %14s\n', '关节', '五次Jerk最优', '普通五次', '三次Jerk最优');
for j = 1:4
    jump5 = 0; jumpc = 0; jump3 = 0;
    for mid = 2:4
        idx_L = find(t_global <= t_wp5(mid), 1, 'last');
        idx_R = find(t_global >= t_wp5(mid), 1, 'first');
        if ~isempty(idx_L) && ~isempty(idx_R)
            jump5 = max(jump5, abs(AL_all(idx_R, j) - AL_all(idx_L, j)));
        end
        idx_L = find(t_global_conv <= t_wpc(mid), 1, 'last');
        idx_R = find(t_global_conv >= t_wpc(mid), 1, 'first');
        if ~isempty(idx_L) && ~isempty(idx_R)
            jumpc = max(jumpc, abs(AL_conv(idx_R, j) - AL_conv(idx_L, j)));
        end
        idx_L = find(t_global_3rd <= t_wp3(mid), 1, 'last');
        idx_R = find(t_global_3rd >= t_wp3(mid), 1, 'first');
        if ~isempty(idx_L) && ~isempty(idx_R)
            jump3 = max(jump3, abs(AL_3rd(idx_R, j) - AL_3rd(idx_L, j)));
        end
    end
    fprintf('%-14s  %14.4f  %14.4f  %14.4f\n', joint_short{j}, jump5, jumpc, jump3);
end

% --- 2.9 等效惯量范围 ---
fprintf('\n--- 9. 等效转动惯量沿轨迹范围 (kg·m²) ---\n');
fprintf('%-14s  %14s  %14s\n', '关节', '最小值', '最大值');
for j = 1:4
    all_J = [J_time_opt(:,j); J_time_conv(:,j); J_time_3rd(:,j)];
    fprintf('%-14s  %14.4f  %14.4f\n', joint_short{j}, min(all_J), max(all_J));
end

% --- 2.10 标称力矩峰值 ---
fprintf('\n--- 10. 标称总驱动力矩峰值 (N·m) ---\n');
fprintf('%-14s  %14s  %14s  %14s\n', '关节', '五次Jerk最优', '普通五次', '三次Jerk最优');
for j = 1:4
    fprintf('%-14s  %14.4f  %14.4f  %14.4f\n', joint_short{j}, ...
        max(abs(tau_nom_opt(:,j))), max(abs(tau_nom_conv(:,j))), max(abs(tau_nom_3rd(:,j))));
end

% --- 2.11 重力维持力矩范围 ---
fprintf('\n--- 11. 重力维持力矩范围 (N·m) ---\n');
fprintf('%-14s  %14s  %14s  %14s\n', '关节', '最小值', '最大值', '|最大值|');
for j = 1:4
    g_all = [tau_grav_opt(:,j); tau_grav_conv(:,j); tau_grav_3rd(:,j)];
    fprintf('%-14s  %14.4f  %14.4f  %14.4f\n', joint_short{j}, min(g_all), max(g_all), max(abs(g_all)));
end

% --- 2.12 Fp 统计 ---
fprintf('\n--- 12. 极大熵平滑目标函数 Fp 统计 ---\n');
Fp_opt_t = sum(Fp_sample_opt, 2);
Fp_conv_t = sum(Fp_sample_conv, 2);
Fp_3rd_t = sum(Fp_sample_3rd, 2);
fprintf('%-20s  %14s  %14s  %14s\n', '指标', '五次Jerk最优', '普通五次', '三次Jerk最优');
fprintf('%-20s  %14.6f  %14.6f  %14.6f\n', 'Fp 峰值', max(Fp_opt_t), max(Fp_conv_t), max(Fp_3rd_t));
fprintf('%-20s  %14.6f  %14.6f  %14.6f\n', 'Fp 均值', mean(Fp_opt_t), mean(Fp_conv_t), mean(Fp_3rd_t));
fprintf('%-20s  %14.6f  %14.6f  %14.6f\n', 'Fp 标准差', std(Fp_opt_t), std(Fp_conv_t), std(Fp_3rd_t));

fprintf('\n================================================================\n');
fprintf('     数据报告结束\n');
fprintf('================================================================\n');

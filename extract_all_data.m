%% 运行 main.m 后提取论文所需全部数据（四方案对比）
run('main.m');

fprintf('\n\n');
fprintf('================================================================\n');
fprintf('     论文第四章所需全部仿真数据 (四方案)\n');
fprintf('================================================================\n');

labels_4 = {'五次(脆弱度)', '五次(均匀)', '普通五次', '三次最优'};

%% 1. 脆弱度权重
fprintf('\n--- 1. 脆弱度权重 ---\n');
fprintf('w (脆弱度加权) = [%.4f, %.4f, %.4f, %.4f]\n', w);
fprintf('w (均匀加权)   = [%.4f, %.4f, %.4f, %.4f]\n', w_uniform);
fprintf('J_ii_max (沿轨迹) = [%.2f, %.2f, %.2f, %.2f]\n', vuln_results.J_diag_max);
fprintf('tau_hold (沿轨迹) = [%.2f, %.2f, %.2f, %.2f]\n', vuln_results.tau_hold);
fprintf('tau_net  (沿轨迹) = [%.2f, %.2f, %.2f, %.2f]\n', vuln_results.net_torque);

%% 2. 时间分配
fprintf('\n--- 2. 时间分配 ---\n');
fprintf('五次(脆弱度): dt = [%.3f, %.3f, %.3f, %.3f], 总 = %.3f s\n', T_opt, sum(T_opt));
fprintf('五次(均匀):   dt = [%.3f, %.3f, %.3f, %.3f], 总 = %.3f s\n', T_uni, sum(T_uni));
fprintf('普通五次:     dt = [%.3f, %.3f, %.3f, %.3f], 总 = %.3f s\n', T_conv, sum(T_conv));
fprintf('三次最优:     dt = [%.3f, %.3f, %.3f, %.3f], 总 = %.3f s\n', T_3rd, sum(T_3rd));
fprintf('SQP 迭代次数 (脆弱度): %d, exitflag=%d\n', output.iterations, exitflag);
fprintf('SQP 迭代次数 (均匀):   %d, exitflag=%d\n', output_uni.iterations, exitflag_uni);

%% 3. 关节角范围
fprintf('\n--- 3. 关节角范围 (deg) ---\n');
jl = {'theta0', 'theta1', 'theta4', 'theta5'};
for j = 1:4
    fprintf('  %s: [%.2f, %.2f]\n', jl{j}, rad2deg(min(TH_all(:,j))), rad2deg(max(TH_all(:,j))));
end

%% 4. 角速度峰值
fprintf('\n--- 4. 角速度峰值 (rad/s) ---\n');
fprintf('%-10s %14s %14s %14s %14s\n', '关节', labels_4{:});
for j = 1:4
    fprintf('%-10s %14.4f %14.4f %14.4f %14.4f\n', jl{j}, ...
        max(abs(OM_all(:,j))), max(abs(OM_uni(:,j))), max(abs(OM_conv(:,j))), max(abs(OM_3rd(:,j))));
end

%% 5. 角加速度峰值
fprintf('\n--- 5. 角加速度峰值 (rad/s^2) ---\n');
fprintf('%-10s %14s %14s %14s %14s\n', '关节', labels_4{:});
for j = 1:4
    fprintf('%-10s %14.4f %14.4f %14.4f %14.4f\n', jl{j}, ...
        max(abs(AL_all(:,j))), max(abs(AL_uni(:,j))), max(abs(AL_conv(:,j))), max(abs(AL_3rd(:,j))));
end

%% 6. Jerk 峰值
fprintf('\n--- 6. Jerk 峰值 (rad/s^3) ---\n');
fprintf('%-10s %14s %14s %14s %14s\n', '关节', labels_4{:});
for j = 1:4
    fprintf('%-10s %14.4f %14.4f %14.4f %14.4f\n', jl{j}, ...
        max(abs(JK_all(:,j))), max(abs(JK_uni(:,j))), max(abs(JK_conv(:,j))), max(abs(JK_3rd(:,j))));
end

%% 7. Jerk RMS
fprintf('\n--- 7. Jerk RMS (rad/s^3) ---\n');
fprintf('%-10s %14s %14s %14s %14s\n', '关节', labels_4{:});
for j = 1:4
    fprintf('%-10s %14.4f %14.4f %14.4f %14.4f\n', jl{j}, ...
        rms(JK_all(:,j)), rms(JK_uni(:,j)), rms(JK_conv(:,j)), rms(JK_3rd(:,j)));
end

%% 8. Jerk 段交界跳变量
fprintf('\n--- 8. Jerk 段交界跳变量 (rad/s^3) ---\n');

fprintf('\n  五次(脆弱度):\n');
for mid = 1:3
    fprintf('    途径点 %d: ', mid+1);
    for j = 1:4
        [~,~,~,jk_end_v] = traj_5th_order(T_opt(mid), T_opt(mid), ...
            waypoints(mid).theta(j), waypoints(mid).omega(j), waypoints(mid).alpha(j), ...
            waypoints(mid+1).theta(j), waypoints(mid+1).omega(j), waypoints(mid+1).alpha(j));
        [~,~,~,jk_start_v] = traj_5th_order(0, T_opt(mid+1), ...
            waypoints(mid+1).theta(j), waypoints(mid+1).omega(j), waypoints(mid+1).alpha(j), ...
            waypoints(mid+2).theta(j), waypoints(mid+2).omega(j), waypoints(mid+2).alpha(j));
        fprintf('%s=%.6f ', jl{j}, abs(jk_start_v - jk_end_v));
    end
    fprintf('\n');
end

fprintf('\n  五次(均匀):\n');
for mid = 1:3
    fprintf('    途径点 %d: ', mid+1);
    for j = 1:4
        [~,~,~,jk_end_v] = traj_5th_order(T_uni(mid), T_uni(mid), ...
            wp_uni(mid).theta(j), wp_uni(mid).omega(j), wp_uni(mid).alpha(j), ...
            wp_uni(mid+1).theta(j), wp_uni(mid+1).omega(j), wp_uni(mid+1).alpha(j));
        [~,~,~,jk_start_v] = traj_5th_order(0, T_uni(mid+1), ...
            wp_uni(mid+1).theta(j), wp_uni(mid+1).omega(j), wp_uni(mid+1).alpha(j), ...
            wp_uni(mid+2).theta(j), wp_uni(mid+2).omega(j), wp_uni(mid+2).alpha(j));
        fprintf('%s=%.6f ', jl{j}, abs(jk_start_v - jk_end_v));
    end
    fprintf('\n');
end

fprintf('\n  普通五次:\n');
for mid = 1:3
    fprintf('    途径点 %d: ', mid+1);
    for j = 1:4
        [~,~,~,jk_end_v] = traj_5th_order(T_conv(mid), T_conv(mid), ...
            wp_conv(mid).theta(j), wp_conv(mid).omega(j), wp_conv(mid).alpha(j), ...
            wp_conv(mid+1).theta(j), wp_conv(mid+1).omega(j), wp_conv(mid+1).alpha(j));
        [~,~,~,jk_start_v] = traj_5th_order(0, T_conv(mid+1), ...
            wp_conv(mid+1).theta(j), wp_conv(mid+1).omega(j), wp_conv(mid+1).alpha(j), ...
            wp_conv(mid+2).theta(j), wp_conv(mid+2).omega(j), wp_conv(mid+2).alpha(j));
        fprintf('%s=%.6f ', jl{j}, abs(jk_start_v - jk_end_v));
    end
    fprintf('\n');
end

fprintf('\n  三次最优:\n');
for mid = 1:3
    fprintf('    途径点 %d: ', mid+1);
    for j = 1:4
        [~,~,~,jk_end_v] = traj_3rd_order(T_3rd(mid), T_3rd(mid), ...
            joint_angles(mid,j), omega_3rd_all(mid,j), ...
            joint_angles(mid+1,j), omega_3rd_all(mid+1,j));
        [~,~,~,jk_start_v] = traj_3rd_order(0, T_3rd(mid+1), ...
            joint_angles(mid+1,j), omega_3rd_all(mid+1,j), ...
            joint_angles(mid+2,j), omega_3rd_all(mid+2,j));
        fprintf('%s=%.6f ', jl{j}, abs(jk_start_v - jk_end_v));
    end
    fprintf('\n');
end

%% 9. 力矩峰值（含扰动）
fprintf('\n--- 9. 力矩峰值 (含扰动, Nm) ---\n');
fprintf('%-10s %14s %14s %14s %14s\n', '关节', labels_4{:});
for j = 1:4
    fprintf('%-10s %14.4f %14.4f %14.4f %14.4f\n', jl{j}, ...
        max(abs(TAU_all(:,j))), max(abs(TAU_uni(:,j))), max(abs(TAU_conv(:,j))), max(abs(TAU_3rd(:,j))));
end

%% 10. 极大熵目标函数 Fp (用脆弱度权重w对所有方案统一衡量)
fprintf('\n--- 10. 极大熵目标函数 Fp (脆弱度权重w) ---\n');
Fp_opt_v  = zeros(1, length(t_global));
Fp_uni_v  = zeros(1, length(t_global_uni));
Fp_conv_v = zeros(1, length(t_global_conv));
Fp_3rd_v  = zeros(1, length(t_global_3rd));
for ii = 1:length(t_global)
    x_m = w .* JK_all(ii,:).^2;
    mx = max(x_m); Fp_opt_v(ii) = mx + (1/p)*log(sum(exp(p*(x_m - mx))));
end
for ii = 1:length(t_global_uni)
    x_m = w .* JK_uni(ii,:).^2;
    mx = max(x_m); Fp_uni_v(ii) = mx + (1/p)*log(sum(exp(p*(x_m - mx))));
end
for ii = 1:length(t_global_conv)
    x_m = w .* JK_conv(ii,:).^2;
    mx = max(x_m); Fp_conv_v(ii) = mx + (1/p)*log(sum(exp(p*(x_m - mx))));
end
for ii = 1:length(t_global_3rd)
    x_m = w .* JK_3rd(ii,:).^2;
    mx = max(x_m); Fp_3rd_v(ii) = mx + (1/p)*log(sum(exp(p*(x_m - mx))));
end
fprintf('  五次(脆弱度): peak=%.4f, mean=%.4f\n', max(Fp_opt_v), mean(Fp_opt_v));
fprintf('  五次(均匀):   peak=%.4f, mean=%.4f\n', max(Fp_uni_v), mean(Fp_uni_v));
fprintf('  普通五次:     peak=%.4f, mean=%.4f\n', max(Fp_conv_v), mean(Fp_conv_v));
fprintf('  三次最优:     peak=%.4f, mean=%.4f\n', max(Fp_3rd_v), mean(Fp_3rd_v));

%% 11. 加权Jerk峰值 (w_j * Jerk_j^2) 按关节分解
fprintf('\n--- 11. 加权Jerk峰值 w_j*|Jerk_j|^2_peak ---\n');
fprintf('%-10s %14s %14s %14s %14s\n', '关节', labels_4{:});
for j = 1:4
    fprintf('%-10s %14.4f %14.4f %14.4f %14.4f\n', jl{j}, ...
        w(j)*max(JK_all(:,j).^2), w(j)*max(JK_uni(:,j).^2), ...
        w(j)*max(JK_conv(:,j).^2), w(j)*max(JK_3rd(:,j).^2));
end

%% 12. 等效惯量范围
fprintf('\n--- 12. 等效惯量范围 (沿轨迹, kg·m²) ---\n');
for j = 1:4
    fprintf('  %s: [%.4f, %.4f]\n', jl{j}, min(J_time_opt(:,j)), max(J_time_opt(:,j)));
end

fprintf('\n================================================================\n');
fprintf('     数据提取完毕\n');
fprintf('================================================================\n');

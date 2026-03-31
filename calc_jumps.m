% calc_jumps.m - 在 main.m 运行后计算段交界处的跳变量

joint_short = {'基座θ₀', '关节θ₁', '关节θ₄', '关节θ₅'};
t_wp5 = [0, cumsum(T_opt)];
T_conv_vals = sum(T_opt)/4 * ones(1,4);
t_wpc = [0, cumsum(T_conv_vals)];
t_wp3 = [0, cumsum(T_3rd)];

fprintf('\n--- Jerk 段交界最大跳变量 (rad/s³) ---\n');
fprintf('%-14s  %14s  %14s  %14s\n', '关节', '五次Jerk最优', '普通五次', '三次Jerk最优');
for j = 1:4
    jump5 = 0; jumpc = 0; jump3 = 0;
    for mid = 2:4
        [~, idx5] = min(abs(t_global - t_wp5(mid)));
        if idx5 > 1 && idx5 < length(t_global)
            jump5 = max(jump5, abs(JK_all(idx5+1, j) - JK_all(idx5-1, j)));
        end
        [~, idxc] = min(abs(t_global_conv - t_wpc(mid)));
        if idxc > 1 && idxc < length(t_global_conv)
            jumpc = max(jumpc, abs(JK_conv(idxc+1, j) - JK_conv(idxc-1, j)));
        end
        [~, idx3] = min(abs(t_global_3rd - t_wp3(mid)));
        if idx3 > 1 && idx3 < length(t_global_3rd)
            jump3 = max(jump3, abs(JK_3rd(idx3+1, j) - JK_3rd(idx3-1, j)));
        end
    end
    fprintf('%-14s  %14.4f  %14.4f  %14.4f\n', joint_short{j}, jump5, jumpc, jump3);
end

fprintf('\n--- 角加速度段交界最大跳变量 (rad/s²) ---\n');
fprintf('%-14s  %14s  %14s  %14s\n', '关节', '五次Jerk最优', '普通五次', '三次Jerk最优');
for j = 1:4
    jump5 = 0; jumpc = 0; jump3 = 0;
    for mid = 2:4
        [~, idx5] = min(abs(t_global - t_wp5(mid)));
        if idx5 > 1 && idx5 < length(t_global)
            jump5 = max(jump5, abs(AL_all(idx5+1, j) - AL_all(idx5-1, j)));
        end
        [~, idxc] = min(abs(t_global_conv - t_wpc(mid)));
        if idxc > 1 && idxc < length(t_global_conv)
            jumpc = max(jumpc, abs(AL_conv(idxc+1, j) - AL_conv(idxc-1, j)));
        end
        [~, idx3] = min(abs(t_global_3rd - t_wp3(mid)));
        if idx3 > 1 && idx3 < length(t_global_3rd)
            jump3 = max(jump3, abs(AL_3rd(idx3+1, j) - AL_3rd(idx3-1, j)));
        end
    end
    fprintf('%-14s  %14.4f  %14.4f  %14.4f\n', joint_short{j}, jump5, jumpc, jump3);
end

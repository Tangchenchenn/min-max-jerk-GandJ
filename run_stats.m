% 运行main获取所有数据，然后打印详细统计
main;

fprintf('\n\n========== 详细统计数据 ==========\n');
fprintf('最优时间分配: [%.3f, %.3f, %.3f, %.3f] 总=%.3f\n', T_opt, sum(T_opt));
fprintf('均分时间分配: [%.3f, %.3f, %.3f, %.3f] 总=%.3f\n', T_conv, sum(T_conv));
fprintf('三次最优时间: [%.3f, %.3f, %.3f, %.3f] 总=%.3f\n', T_3rd, sum(T_3rd));
fprintf('五次最优Fp最终值: %.6f\n', fval);
fprintf('脆弱度权重w: [%.4f, %.4f, %.4f, %.4f]\n', w);

fprintf('\n--- Jerk峰值 (rad/s^3) ---\n');
fprintf('关节\t\t五次最优\t普通五次\t三次最优\n');
for j=1:4
    fprintf('Joint%d\t\t%.4f\t\t%.4f\t\t%.4f\n', j, max(abs(JK_all(:,j))), max(abs(JK_conv(:,j))), max(abs(JK_3rd(:,j))));
end

fprintf('\n--- Jerk RMS (rad/s^3) ---\n');
fprintf('关节\t\t五次最优\t\t普通五次\t\t三次最优\n');
for j=1:4
    fprintf('Joint%d\t\t%.6f\t%.6f\t%.6f\n', j, rms(JK_all(:,j)), rms(JK_conv(:,j)), rms(JK_3rd(:,j)));
end

fprintf('\n--- 角速度峰值 (rad/s) ---\n');
for j=1:4
    fprintf('Joint%d\t\t%.4f\t\t%.4f\t\t%.4f\n', j, max(abs(OM_all(:,j))), max(abs(OM_conv(:,j))), max(abs(OM_3rd(:,j))));
end

fprintf('\n--- 角加速度峰值 (rad/s^2) ---\n');
for j=1:4
    fprintf('Joint%d\t\t%.4f\t\t%.4f\t\t%.4f\n', j, max(abs(AL_all(:,j))), max(abs(AL_conv(:,j))), max(abs(AL_3rd(:,j))));
end

fprintf('\n--- Fp(t)统计 ---\n');
fprintf('五次最优: max=%.6f  mean=%.6f  std=%.6f\n', max(Fp_smooth_opt), mean(Fp_smooth_opt), std(Fp_smooth_opt));
fprintf('普通五次: max=%.6f  mean=%.6f  std=%.6f\n', max(Fp_smooth_conv), mean(Fp_smooth_conv), std(Fp_smooth_conv));
fprintf('三次最优: max=%.6f  mean=%.6f  std=%.6f\n', max(Fp_smooth_3rd), mean(Fp_smooth_3rd), std(Fp_smooth_3rd));

fprintf('\n--- 加速度段交界跳变 ---\n');
t_wp = [0, cumsum(T_opt)];
for j=1:4
    jumps = [];
    for k=2:length(t_wp)-1
        [~,idx] = min(abs(t_global - t_wp(k)));
        if idx > 1 && idx < length(t_global)
            jump = abs(AL_all(idx+1,j) - AL_all(idx-1,j));
            jumps(end+1) = jump;
        end
    end
    fprintf('Joint%d 五次最优: max_jump=%.6f\n', j, max(jumps));
end
t_wp_c = [0, cumsum(T_conv)];
for j=1:4
    jumps = [];
    for k=2:length(t_wp_c)-1
        [~,idx] = min(abs(t_global_conv - t_wp_c(k)));
        if idx > 1 && idx < length(t_global_conv)
            jump = abs(AL_conv(idx+1,j) - AL_conv(idx-1,j));
            jumps(end+1) = jump;
        end
    end
    fprintf('Joint%d 普通五次: max_jump=%.6f\n', j, max(jumps));
end

fprintf('\n--- Jerk段交界跳变 ---\n');
for j=1:4
    jumps = [];
    for k=2:length(t_wp)-1
        [~,idx] = min(abs(t_global - t_wp(k)));
        if idx > 1 && idx < length(t_global)
            jump = abs(JK_all(idx+1,j) - JK_all(idx-1,j));
            jumps(end+1) = jump;
        end
    end
    fprintf('Joint%d 五次最优Jerk跳变: max=%.6f [%s]\n', j, max(jumps), num2str(jumps,'%.4f '));
end
t_wp_3 = [0, cumsum(T_3rd)];
for j=1:4
    jumps = [];
    for k=2:length(t_wp_3)-1
        [~,idx] = min(abs(t_global_3rd - t_wp_3(k)));
        if idx > 1 && idx < length(t_global_3rd)
            jump = abs(JK_3rd(idx+1,j) - JK_3rd(idx-1,j));
            jumps(end+1) = jump;
        end
    end
    fprintf('Joint%d 三次最优Jerk跳变: max=%.6f [%s]\n', j, max(jumps), num2str(jumps,'%.4f '));
end

fprintf('\n--- 惯量范围 ---\n');
for j=1:4
    fprintf('Joint%d: 五次最优 [%.2f ~ %.2f]\n', j, min(J_time_opt(:,j)), max(J_time_opt(:,j)));
end

fprintf('\n--- 加权Jerk^2峰值 (目标函数采样) ---\n');
for j=1:4
    fprintf('Joint%d: 五次最优=%.6f 普通五次=%.6f 三次最优=%.6f\n', j, ...
        max(Fp_sample_opt(:,j)), max(Fp_sample_conv(:,j)), max(Fp_sample_3rd(:,j)));
end

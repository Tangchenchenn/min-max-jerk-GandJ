% plot_torque_and_gravity.m
% 沿三种轨迹计算并绘制：
%   图A — 各关节标称总驱动力矩（不含扰动）随时间变化
%   图B — 各关节重力维持力矩（克服重力等静载荷的基础力矩）随时间变化
%
% *** 需在 main.m 运行完毕后执行（依赖工作区变量） ***

if ~exist('TH_all','var') || ~exist('TH_conv','var') || ~exist('TH_3rd','var')
    error('请先运行 main.m 使工作区包含 TH_all, TH_conv, TH_3rd 等变量');
end

%% 1. 沿三条轨迹分别计算
fprintf('计算五次Jerk最优轨迹的力矩...\n');
[tau_nom_opt,  tau_grav_opt]  = compute_torques_along(TH_all,  OM_all,  AL_all,  dyn_robot, motor_params.I_base);
fprintf('计算普通五次轨迹的力矩...\n');
[tau_nom_conv, tau_grav_conv] = compute_torques_along(TH_conv, OM_conv, AL_conv, dyn_robot, motor_params.I_base);
fprintf('计算三次Jerk最优轨迹的力矩...\n');
[tau_nom_3rd,  tau_grav_3rd]  = compute_torques_along(TH_3rd,  OM_3rd,  AL_3rd,  dyn_robot, motor_params.I_base);

%% 2. 绘图参数
joint_labels = {'\fontname{SimSun}基座 \theta_0', ...
                '\fontname{SimSun}关节O_1 \theta_1', ...
                '\fontname{SimSun}关节D \theta_4', ...
                '\fontname{SimSun}关节O_5 \theta_5'};
colors = {'r', [0 0.6 0], 'b', [0.6 0 0.6]};
method_names = {'\fontname{SimSun}五次Jerk最优', ...
                '\fontname{SimSun}普通五次', ...
                '\fontname{SimSun}三次Jerk最优'};

fig_dir = 'figures';
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end

save_both = @(fh, name) cellfun(@(f) f(), ...
    {@() saveas(fh, fullfile(fig_dir, [name, '.png'])), ...
     @() savefig(fh, fullfile(fig_dir, [name, '.fig']))});

t_wp_opt = [0, cumsum(T_opt)];

%% 3. 图A: 标称总驱动力矩（不含扰动）
fig_tau = figure('Name', '标称总驱动力矩', 'Position', [50, 50, 1100, 900], 'Visible', 'off');
for j = 1:4
    subplot(4, 1, j); hold on; grid on;
    h1 = plot(t_global,      tau_nom_opt(:, j),  '-',  'Color', colors{j}, 'LineWidth', 2.0);
    h2 = plot(t_global_conv, tau_nom_conv(:, j), '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5);
    h3 = plot(t_global_3rd,  tau_nom_3rd(:, j),  ':',  'Color', [0.8 0.4 0.4], 'LineWidth', 1.8);
    for kk = 1:length(t_wp_opt)
        xline(t_wp_opt(kk), ':', 'Color', [0.7 0.7 0.7], 'LineWidth', 0.5);
    end
    ylabel([joint_labels{j}, ' (N\cdotm)']);
    if j == 1
        title('\fontname{SimSun}关节标称总驱动力矩随时间变化 (不含扰动, 三种规划方法对比)');
    end
    if j == 4, xlabel('\fontname{SimSun}时间 t (s)'); end
    legend([h1 h2 h3], method_names, 'Location', 'best');
end
save_both(fig_tau, 'joint_torque_nominal');
fprintf('已保存: figures/joint_torque_nominal.png/.fig\n');

%% 4. 图B: 重力维持力矩
fig_grav = figure('Name', '重力维持力矩', 'Position', [50, 50, 1100, 900], 'Visible', 'off');
for j = 1:4
    subplot(4, 1, j); hold on; grid on;
    h1 = plot(t_global,      tau_grav_opt(:, j),  '-',  'Color', colors{j}, 'LineWidth', 2.0);
    h2 = plot(t_global_conv, tau_grav_conv(:, j), '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5);
    h3 = plot(t_global_3rd,  tau_grav_3rd(:, j),  ':',  'Color', [0.8 0.4 0.4], 'LineWidth', 1.8);
    for kk = 1:length(t_wp_opt)
        xline(t_wp_opt(kk), ':', 'Color', [0.7 0.7 0.7], 'LineWidth', 0.5);
    end
    ylabel([joint_labels{j}, ' (N\cdotm)']);
    if j == 1
        title('\fontname{SimSun}克服重力等静载荷的基础维持力矩 \tau_{hold} 随时间变化');
    end
    if j == 4, xlabel('\fontname{SimSun}时间 t (s)'); end
    legend([h1 h2 h3], method_names, 'Location', 'best');
end
save_both(fig_grav, 'joint_torque_gravity');
fprintf('已保存: figures/joint_torque_gravity.png/.fig\n');

%% 5. 打印峰值统计
fprintf('\n=== 标称总驱动力矩峰值 (N·m) ===\n');
fprintf('%-14s  %14s  %14s  %14s\n', '关节', '五次Jerk最优', '普通五次', '三次Jerk最优');
joint_short = {'基座θ₀', '关节θ₁', '关节θ₄', '关节θ₅'};
for j = 1:4
    fprintf('%-14s  %14.4f  %14.4f  %14.4f\n', ...
        joint_short{j}, max(abs(tau_nom_opt(:,j))), max(abs(tau_nom_conv(:,j))), max(abs(tau_nom_3rd(:,j))));
end

fprintf('\n=== 重力维持力矩范围 (N·m, 三条轨迹合并统计) ===\n');
fprintf('%-14s  %14s  %14s  %14s\n', '关节', '最小值', '最大值', '|最大值|');
for j = 1:4
    g_all = [tau_grav_opt(:,j); tau_grav_conv(:,j); tau_grav_3rd(:,j)];
    fprintf('%-14s  %14.4f  %14.4f  %14.4f\n', ...
        joint_short{j}, min(g_all), max(g_all), max(abs(g_all)));
end

fprintf('\n完成。\n');

% replot_trajectory.m — 在 main.m 运行后重新绘制末端轨迹图（含安全避让区域）
% 依赖工作区变量: XYZ_all, XYZ_conv, XYZ_3rd, P_W, R_safe, num_waypoints

if ~exist('XYZ_all','var')
    error('请先运行 main.m');
end

fig_dir = 'figures';
save_both = @(fh, name) cellfun(@(f) f(), ...
    {@() saveas(fh, fullfile(fig_dir, [name, '.png'])), ...
     @() savefig(fh, fullfile(fig_dir, [name, '.fig']))});

fig10 = figure('Name', '末端轨迹对比', 'Position', [100, 100, 900, 700], 'Visible', 'off');

ice_center = [1.35, 0, 1.80];
theta_cyl = linspace(0, 2*pi, 80);
z_cyl_lo = 1.70; z_cyl_hi = 1.90;
x_cyl = ice_center(1) + R_safe * cos(theta_cyl);
y_cyl = ice_center(2) + R_safe * sin(theta_cyl);
[TH_cyl, Z_cyl] = meshgrid(theta_cyl, linspace(z_cyl_lo, z_cyl_hi, 2));
X_cyl = ice_center(1) + R_safe * cos(TH_cyl);
Y_cyl = ice_center(2) + R_safe * sin(TH_cyl);
surf(X_cyl, Y_cyl, Z_cyl, 'FaceColor', [1 0.85 0.85], 'FaceAlpha', 0.3, ...
    'EdgeColor', [0.8 0.3 0.3], 'EdgeAlpha', 0.15); hold on;
plot3(x_cyl, y_cyl, ice_center(3)*ones(size(x_cyl)), '-', ...
    'Color', [0.8 0.2 0.2], 'LineWidth', 1.5);
plot3(ice_center(1), ice_center(2), ice_center(3), 'r+', 'MarkerSize', 12, 'LineWidth', 2);
text(ice_center(1)+0.02, ice_center(2)+0.02, ice_center(3)+0.03, ...
    sprintf('\\fontname{SimSun}绝缘子中心\n\\fontname{SimSun}R_{safe}=%.0fmm', R_safe*1000), 'FontSize', 9, 'Color', [0.7 0 0]);

h1 = plot3(XYZ_all(:,1),  XYZ_all(:,2),  XYZ_all(:,3),  'b-',  'LineWidth', 2.5);
h2 = plot3(XYZ_conv(:,1), XYZ_conv(:,2), XYZ_conv(:,3), 'r--', 'LineWidth', 2.0);
h3 = plot3(XYZ_3rd(:,1),  XYZ_3rd(:,2),  XYZ_3rd(:,3),  'm:',  'LineWidth', 2.0);
for i = 1:num_waypoints
    plot3(P_W(i,1), P_W(i,2), P_W(i,3), 'ko', 'MarkerSize', 10, 'MarkerFaceColor', [0.2 0.8 0.2]);
    text(P_W(i,1), P_W(i,2), P_W(i,3)+0.02, sprintf('P_%d', i), 'FontSize', 11);
end
grid on; axis equal; xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('\fontname{SimSun}末端轨迹对比 (三种规划方法, 含安全避让区域)');
legend([h1 h2 h3], {'\fontname{SimSun}五次Jerk最优', '\fontname{SimSun}普通五次多项式', '\fontname{SimSun}三次Jerk最优'}, 'Location', 'best');
view(30, 25);
save_both(fig10, 'trajectory_3d');
fprintf('已保存: figures/trajectory_3d.png/.fig (含安全避让区域)\n');

%% 直接调用 compute_inertia_at 检查 J44 和 J55 的真实数值
clear; clc;
dyn_robot = init_dyn_params();
motor_params = struct('I_base', 2.5);

wp = [
    -0.7302, 2.4136, 2.0290, 0.2893;
    -0.8540, 2.2156, 1.9337, 0.3803;
    -1.0420, 2.0900, 1.5330, 0.1830;
    -1.0420, 2.0900, 1.5330, 0.1830;
    -0.8540, 2.2156, 1.9337, 0.3803
];

fprintf('直接调用 compute_inertia_at 检查:\n');
fprintf('J_diag = [I_eq, J_matrix(1,1), J_matrix(2,2), J_matrix(3,3)]\n');
fprintf('       = [I_eq, J11,           J44,           J55]\n\n');

for i = 1:5
    th1 = wp(i,2); th4 = wp(i,3); th5 = wp(i,4);
    [J_diag, G_vec, ok] = compute_inertia_at(th1, th4, th5, dyn_robot, motor_params.I_base);
    
    if ok
        fprintf('P%d: th1=%.2f° th4=%.2f° th5=%.2f°\n', i, rad2deg(th1), rad2deg(th4), rad2deg(th5));
        fprintf('  J_diag = [I_eq=%.4f, J11=%.4f, J44=%.4f, J55=%.4f]\n', ...
            J_diag(1), J_diag(2), J_diag(3), J_diag(4));
        fprintf('  J44 vs J55: J44=%.4f, J55=%.4f, J44>J55? %s\n\n', ...
            J_diag(3), J_diag(4), string(J_diag(3)>J_diag(4)));
    else
        fprintf('P%d: 闭环约束不可解!\n', i);
    end
end

%% 也检查 dynamics_planar 直接输出
fprintf('\n===== 直接调用 dynamics_planar 验证 =====\n');
l = dyn_robot.l;
for i = 1:3
    th1 = wp(i,2); th4 = wp(i,3); th5 = wp(i,4);
    
    P_val = l(5)*cos(th5) + l(4)*cos(th4) - l(1)*cos(th1);
    Q_val = l(5)*sin(th5) + l(4)*sin(th4) - l(1)*sin(th1);
    U_val = P_val^2 + Q_val^2;
    dAC = sqrt(U_val);
    
    val2 = (U_val + l(2)^2 - l(3)^2) / (2 * l(2)) / dAC;
    val3 = (l(2)^2 - U_val - l(3)^2) / (2 * l(3)) / dAC;
    
    th2 = atan2(Q_val, P_val) + acos(val2);
    th3 = atan2(Q_val, P_val) + acos(val3);
    
    theta_full = [th1, th2, th3, th4, th5];
    partials = calc_jacobian_partials(theta_full, dyn_robot);
    [J_matrix, G_torque] = dynamics_planar(theta_full, partials, dyn_robot);
    
    fprintf('P%d: th=[%.2f° %.2f° %.2f° %.2f° %.2f°]\n', i, ...
        rad2deg(th1), rad2deg(th2), rad2deg(th3), rad2deg(th4), rad2deg(th5));
    fprintf('  J_matrix diag = [J11=%.4f, J44=%.4f, J55=%.4f]\n', ...
        J_matrix(1,1), J_matrix(2,2), J_matrix(3,3));
    fprintf('  偏导数: d2_4=%.4f d3_4=%.4f d2_5=%.4f d3_5=%.4f\n', ...
        partials.dth2_dth4, partials.dth3_dth4, partials.dth2_dth5, partials.dth3_dth5);
    fprintf('\n');
end

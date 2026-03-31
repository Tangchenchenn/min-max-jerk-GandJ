function [J_diag, G_vec, ok] = compute_inertia_at(th1, th4, th5, dyn_robot, I_base)
% compute_inertia_at  给定三个主动关节角, 求解惯量矩阵对角元素和重力力矩
%
% 输出:
%   J_diag — [I_eq, J11, J44, J55]
%   G_vec  — [G1, G4, G5] 重力力矩
%   ok     — 闭环约束是否可解

    l = dyn_robot.l;
    J_diag = zeros(1,4);
    G_vec  = zeros(1,3);
    ok = false;

    P_val = l(5)*cos(th5) + l(4)*cos(th4) - l(1)*cos(th1);
    Q_val = l(5)*sin(th5) + l(4)*sin(th4) - l(1)*sin(th1);
    U_val = P_val^2 + Q_val^2;
    dAC = sqrt(U_val);

    if dAC <= abs(l(2) - l(3)) || dAC >= (l(2) + l(3)), return; end

    val2 = (U_val + l(2)^2 - l(3)^2) / (2 * l(2)) / dAC;
    val3 = (l(2)^2 - U_val - l(3)^2) / (2 * l(3)) / dAC;
    if abs(val2) > 1 || abs(val3) > 1, return; end

    th2 = atan2(Q_val, P_val) + acos(val2);
    th3 = atan2(Q_val, P_val) + acos(val3);
    if abs(sin(th3 - th2)) < 1e-6, return; end

    theta_full = [th1, th2, th3, th4, th5];
    partials = calc_jacobian_partials(theta_full, dyn_robot);
    [J_matrix, G_torque] = dynamics_planar(theta_full, partials, dyn_robot);

    m = dyn_robot.m; ls = dyn_robot.ls; alpha = dyn_robot.alpha; J_rot = dyn_robot.J;
    Re_r = zeros(1, 5);
    Re_r(1) = ls(1) * cos(th1 + alpha(1));
    Re_r(2) = l(1) * cos(th1) + ls(2) * cos(th2 + alpha(2));
    Re_r(3) = l(5) * cos(th5) + l(4) * cos(th4) + ls(3) * cos(th3 + alpha(3));
    Re_r(4) = l(5) * cos(th5) + ls(4) * cos(th4 + alpha(4));
    Re_r(5) = ls(5) * cos(th5 + alpha(5));

    I_eq = I_base;
    for ii = 1:5
        I_eq = I_eq + J_rot(ii) + m(ii) * Re_r(ii)^2;
    end

    J_diag = [I_eq, J_matrix(1,1), J_matrix(2,2), J_matrix(3,3)];
    G_vec  = G_torque';
    ok = true;
end

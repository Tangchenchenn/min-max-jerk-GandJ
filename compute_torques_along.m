function [tau_nom_all, tau_grav_all] = compute_torques_along(TH, OM, AL, dyn_robot, I_base)
% compute_torques_along  沿轨迹逐点计算标称力矩和重力维持力矩
%
% 输出:
%   tau_nom_all  — N×4 标称总驱动力矩 [tau_0, tau_1, tau_4, tau_5] (不含扰动)
%   tau_grav_all — N×4 重力维持力矩 [0, G1, G4, G5]

    N = size(TH, 1);
    tau_nom_all  = zeros(N, 4);
    tau_grav_all = zeros(N, 4);
    l = dyn_robot.l;

    for ii = 1:N
        th1 = TH(ii, 2); th4 = TH(ii, 3); th5 = TH(ii, 4);

        P_val = l(5)*cos(th5) + l(4)*cos(th4) - l(1)*cos(th1);
        Q_val = l(5)*sin(th5) + l(4)*sin(th4) - l(1)*sin(th1);
        U_val = P_val^2 + Q_val^2;
        dAC = sqrt(U_val);

        val2 = max(min((U_val+l(2)^2-l(3)^2)/(2*l(2)*dAC), 1), -1);
        val3 = max(min((l(2)^2-U_val-l(3)^2)/(2*l(3)*dAC), 1), -1);
        th2 = atan2(Q_val, P_val) + acos(val2);
        th3 = atan2(Q_val, P_val) + acos(val3);

        theta_full = [th1, th2, th3, th4, th5];
        partials = calc_jacobian_partials(theta_full, dyn_robot);
        [J_mat, G_torque] = dynamics_planar(theta_full, partials, dyn_robot);

        om_0 = OM(ii, 1); om_1 = OM(ii, 2); om_4 = OM(ii, 3); om_5 = OM(ii, 4);
        al_0 = AL(ii, 1); al_1 = AL(ii, 2); al_4 = AL(ii, 3); al_5 = AL(ii, 4);

        tau_0 = dynamics_base(theta_full, [om_1, om_4, om_5], om_0, al_0, partials, dyn_robot, I_base);

        q_dd = [al_1; al_4; al_5];
        tau_planar = J_mat * q_dd + G_torque;

        tau_nom_all(ii, :) = [tau_0, tau_planar(1), tau_planar(2), tau_planar(3)];
        tau_grav_all(ii, :) = [0, G_torque(1), G_torque(2), G_torque(3)];
    end
end

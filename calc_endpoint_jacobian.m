function J_T = calc_endpoint_jacobian(theta0, theta_full, robot, dyn_robot)
    % 计算末端 T 点的笛卡尔力到 4 个主动关节力矩的雅可比矩阵 (4×3)
    % 输入:
    %   theta0     : 基座回转角 (rad)
    %   theta_full : [th1, th2, th3, th4, th5] 平面闭链各关节角 (rad)
    %   robot      : 几何参数 (含 l_rod, d, gamma3)
    %   dyn_robot  : 动力学参数 (含连杆长度 l)
    % 输出:
    %   J_T : 4×3 雅可比矩阵, tau_joint = J_T * F_T
    %         其中 F_T = [Fx; Fy; Fz] 为 T 点在世界坐标系下的力

    th1 = theta_full(1); th2 = theta_full(2);
    th4 = theta_full(4); th5 = theta_full(5);
    l1 = dyn_robot.l(1); l2 = dyn_robot.l(2);

    c0 = cos(theta0); s0 = sin(theta0);

    % --- 第一步: B 点在局部平面坐标系 {xB_local, yB_local} 下的坐标 ---
    xA = l1 * cos(th1);
    yA = l1 * sin(th1);
    xD = dyn_robot.l(5) * cos(th5);
    yD = dyn_robot.l(5) * sin(th5);
    xC = xD + dyn_robot.l(4) * cos(th4);
    yC = yD + dyn_robot.l(4) * sin(th4);

    dAC = sqrt((xC - xA)^2 + (yC - yA)^2);
    a = (l2^2 - dyn_robot.l(3)^2 + dAC^2) / (2 * dAC);
    h = sqrt(max(l2^2 - a^2, 0));

    xP = xA + a * (xC - xA) / dAC;
    yP = yA + a * (yC - yA) / dAC;
    xB = xP - h * (yC - yA) / dAC;
    yB = yP + h * (xC - xA) / dAC;

    % --- 第二步: T 点在世界坐标系 {W} 下的坐标对各主动关节角的偏导 ---
    % 世界坐标:
    %   XT = -xB*cos(th0) + (d + l_rod*cos(gamma3))*cos(th0)
    %   YT = -xB*sin(th0) + (d + l_rod*cos(gamma3))*sin(th0)
    %   ZT = yB + l_rod*sin(gamma3)
    %
    % 由于 T 点位置依赖于 th0 和 B 点在平面内的坐标 (xB, yB),
    % 而 xB, yB 依赖于 th1, th4, th5 (通过闭链运动学),
    % 需要用数值差分求解 dxB/dth_i 和 dyB/dth_i

    delta = 1e-7;
    active_angles = [theta0, th1, th4, th5]; % 4 个主动关节

    T_pos_0 = compute_T_world(theta0, theta_full, robot, dyn_robot);
    J_T = zeros(4, 3);

    for j = 1:4
        angles_p = active_angles;
        angles_p(j) = angles_p(j) + delta;

        if j == 1
            theta0_p = angles_p(1);
            theta_full_p = theta_full;
        else
            theta0_p = theta0;
            theta_full_p = theta_full;
            if j == 2, theta_full_p(1) = angles_p(2); end
            if j == 3, theta_full_p(4) = angles_p(3); end
            if j == 4, theta_full_p(5) = angles_p(4); end
        end

        T_pos_p = compute_T_world(theta0_p, theta_full_p, robot, dyn_robot);
        dT_dq = (T_pos_p - T_pos_0) / delta;
        J_T(j, :) = dT_dq'; % 第 j 行 = dT/dq_j (转置后得 tau_j = dT/dq_j · F)
    end
end

function T_pos = compute_T_world(theta0, theta_full, robot, dyn_robot)
    th1 = theta_full(1); th4 = theta_full(4); th5 = theta_full(5);
    l1 = dyn_robot.l(1); l2 = dyn_robot.l(2); l3 = dyn_robot.l(3);
    l4 = dyn_robot.l(4); l5 = dyn_robot.l(5);

    xA = l1 * cos(th1); yA = l1 * sin(th1);
    xD = l5 * cos(th5); yD = l5 * sin(th5);
    xC = xD + l4 * cos(th4); yC = yD + l4 * sin(th4);

    dAC = sqrt((xC - xA)^2 + (yC - yA)^2);
    a = (l2^2 - l3^2 + dAC^2) / (2 * dAC);
    h_val = sqrt(max(l2^2 - a^2, 0));

    xP = xA + a * (xC - xA) / dAC;
    yP = yA + a * (yC - yA) / dAC;
    xB = xP - h_val * (yC - yA) / dAC;
    yB = yP + h_val * (xC - xA) / dAC;

    c0 = cos(theta0); s0 = sin(theta0);
    offset_h = robot.d + robot.l_rod * cos(robot.gamma3);

    XT = -xB * c0 + offset_h * c0;
    YT = -xB * s0 + offset_h * s0;
    ZT = yB + robot.l_rod * sin(robot.gamma3);

    T_pos = [XT; YT; ZT];
end

function [XT, YT, ZT] = FK_deicing(theta0, theta1, theta4, theta5, robot)
    % 输入角度均为弧度 (rad)

    xA = robot.l1 * cos(theta1);
    yA = robot.l1 * sin(theta1);
    xD = robot.l5 * cos(theta5);
    yD = robot.l5 * sin(theta5);
    xC = xD + robot.l4 * cos(theta4);
    yC = yD + robot.l4 * sin(theta4);

    % 2. 求解B点在局部坐标系下的坐标 (双圆交点法)
    % dAC = sqrt((xC - xA)^2 + (yC - yA)^2);
    % 
    % if dAC <= abs(robot.l2 - robot.l3) || dAC >= (robot.l2 + robot.l3)
    %     error('机构卡死或目标点不可达');
    % end
    % 2. 求解B点在局部坐标系下的坐标 (双圆交点法)
    dAC = sqrt((xC - xA)^2 + (yC - yA)^2);

    if dAC <= abs(robot.l2 - robot.l3) || dAC >= (robot.l2 + robot.l3)
        % 【修改这里】：不要直接 error 终止程序，返回 NaN 传递给外层
        XT = NaN; YT = NaN; ZT = NaN;
        return; 
    end

    a = (robot.l2^2 - robot.l3^2 + dAC^2) / (2 * dAC);
    xP = xA + a * (xC - xA) / dAC;
    yP = yA + a * (yC - yA) / dAC;
    h = sqrt(robot.l2^2 - a^2);

    xB = xP - h * (yC - yA) / dAC;
    yB = yP + h * (xC - xA) / dAC;

    % 3. 映射到世界坐标系 {W}
    XB = -xB * cos(theta0);
    YB = -xB * sin(theta0);
    ZB = yB;

    XT = XB + (robot.d + robot.l_rod * cos(robot.gamma3)) * cos(theta0);
    YT = YB + (robot.d + robot.l_rod * cos(robot.gamma3)) * sin(theta0);
    ZT = ZB + robot.l_rod * sin(robot.gamma3);

end

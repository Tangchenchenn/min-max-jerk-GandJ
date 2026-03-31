function [theta0, theta1, theta4, theta5] = IK_deicing(XT, YT, ZT, robot)
    % 1. 求解基座旋转角 theta0 
    theta0 = atan2(YT, XT); % [cite: 36]
    
    % 2. 投影至局部平面坐标系求 xB, yB [cite: 37]
    xB = -sqrt(XT^2 + YT^2) + robot.l_rod * cos(robot.gamma3) + robot.d;
    yB = ZT - robot.l_rod * sin(robot.gamma3); % [cite: 38]
    
    % 求C点坐标 [cite: 40]
    xC = xB + robot.l3 * cos(robot.gamma3);
    yC = yB - robot.l3 * sin(robot.gamma3); % [cite: 41]
    
    % 3. 求解 O-D-C 支链 (求 theta4, theta5) [cite: 43]
    l7 = sqrt(xC^2 + yC^2); % [cite: 44]
    
    % 余弦定理求内角 [cite: 45]
    gamma4 = acos((robot.l4^2 + robot.l5^2 - l7^2) / (2 * robot.l4 * robot.l5));
    gamma5 = acos((robot.l5^2 + l7^2 - robot.l4^2) / (2 * robot.l5 * l7)); % [cite: 46]
    
    theta5 = atan2(yC, xC) - gamma5; % [cite: 48]
    theta4 = pi + theta5 - gamma4;   % [cite: 50]
    
    % 4. 求解 O-A-B 支链 (求 theta1) [cite: 51]
    l6 = sqrt(xB^2 + yB^2); % [cite: 52]
    
    % 余弦定理求内角 (注: 文档公式54与56中gamma符号有出入，这里统一计算A点对应原点的内角) [cite: 53]
    gamma1 = acos((robot.l1^2 + l6^2 - robot.l2^2) / (2 * robot.l1 * l6)); % [cite: 54]
    
    theta1 = gamma1 + atan2(yB, xB); % [cite: 56]
end
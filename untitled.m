robot.l1 = 0.55; 
    robot.l2 = 0.66;
    robot.l3 = 0.50;
    robot.l4 = 0.252;
    robot.l5 = 0.473;

        % 末端执行器相关参数 [cite: 39]
    robot.l_rod =1.1617; % 绝缘杆前端握持点B到绝缘杆末端点E的距离 (需根据实际工况给定具体值)
    robot.d = 0.5;     % 旋转中心T到绝缘杆末端的水平距离 (需根据实际工况给定具体值)
    robot.gamma3 = deg2rad(60); % 连杆l3与水平轴的夹角为60度 [cite: 40]
    
    theta0=0;
    theta1=147.02/180*3.14;
    theta4=120/180*3.14;
    theta5=0;
        xA = robot.l1 * cos(theta1);
    yA = robot.l1 * sin(theta1);
    xD = robot.l5 * cos(theta5);
    yD = robot.l5 * sin(theta5);
    xC = xD + robot.l4 * cos(theta4);
    yC = yD + robot.l4 * sin(theta4);

    % 2. 求解B点在局部坐标系下的坐标 (双圆交点法)
    dAC = sqrt((xC - xA)^2 + (yC - yA)^2);

    if dAC <= abs(robot.l2 - robot.l3) || dAC >= (robot.l2 + robot.l3)
        error('机构卡死或目标点不可达');
    end

    a = (robot.l2^2 - robot.l3^2 + dAC^2) / (2 * dAC);
    xP = xA + a * (xC - xA) / dAC;
    yP = yA + a * (yC - yA) / dAC;
    h = sqrt(robot.l2^2 - a^2);

    xB = xP - h * (yC - yA) / dAC;
    yB = yP + h * (xC - xA) / dAC;

    % 3. 映射到世界坐标系 {W}
    XB = -xB * cos(theta0);
    YB =  xB * sin(theta0);
    ZB = yB;

    XT = XB + (robot.d + robot.l_rod * cos(robot.gamma3)) * cos(theta0);
    YT = YB + (robot.d + robot.l_rod * cos(robot.gamma3)) * sin(theta0);
    ZT = ZB + robot.l_rod * sin(robot.gamma3);
  % XT=0.98387; YT=0; ZT=1.65734;  
  %   % 末端执行器相关参数 [cite: 39]
  %   robot.l_rod =1.1617; % 绝缘杆前端握持点B到绝缘杆末端点E的距离 (需根据实际工况给定具体值)
  %   robot.d = 0.5;     % 旋转中心T到绝缘杆末端的水平距离 (需根据实际工况给定具体值)
  %   robot.gamma3 = deg2rad(60); % 连杆l3与水平轴的夹角为60度 [cite: 40]
  %   % 1. 求解基座旋转角 theta0 
  %   theta0 = atan2(YT, XT); % [cite: 36]
  % 
  %   % 2. 投影至局部平面坐标系求 xB, yB [cite: 37]
  %   xB = -sqrt(XT^2 + YT^2) + robot.l_rod * cos(robot.gamma3) + robot.d;
  %   yB = ZT - robot.l_rod * sin(robot.gamma3); % [cite: 38]
  % 
  %   % 求C点坐标 [cite: 40]
  %   xC = xB + robot.l3 * cos(robot.gamma3);
  %   yC = yB - robot.l3 * sin(robot.gamma3); % [cite: 41]
  % 
  %   % 3. 求解 O-D-C 支链 (求 theta4, theta5) [cite: 43]
  %   l7 = sqrt(xC^2 + yC^2); % [cite: 44]
  % 
  %   % 余弦定理求内角 [cite: 45]
  %   gamma4 = acos((robot.l4^2 + robot.l5^2 - l7^2) / (2 * robot.l4 * robot.l5));
  %   gamma5 = acos((robot.l5^2 + l7^2 - robot.l4^2) / (2 * robot.l5 * l7)); % [cite: 46]
  % 
  %   theta5 = atan2(yC, xC) - gamma5; % [cite: 48]
  %   theta4 = pi + theta5 - gamma4;   % [cite: 50]
  % 
  %   % 4. 求解 O-A-B 支链 (求 theta1) [cite: 51]
  %   l6 = sqrt(xB^2 + yB^2); % [cite: 52]
  % 
  %   % 余弦定理求内角 (注: 文档公式54与56中gamma符号有出入，这里统一计算A点对应原点的内角) [cite: 53]
  %   gamma1 = acos((robot.l1^2 + l6^2 - robot.l2^2) / (2 * robot.l1 * l6)); % [cite: 54]
  % 
  %   theta1 = gamma1 + atan2(yB, xB); % [cite: 56]
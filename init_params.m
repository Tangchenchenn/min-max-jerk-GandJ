function robot = init_params()
    % 根据表(4.2)和文本初始化连杆长度参数 (单位: m) 
    robot.l1 = 0.55; 
    robot.l2 = 0.66;
    robot.l3 = 0.50;
    robot.l4 = 0.252;
    robot.l5 = 0.473;
    
    % 末端执行器相关参数 [cite: 39]
    robot.l_rod =1.1617; % 绝缘杆前端握持点B到绝缘杆末端点E的距离 (需根据实际工况给定具体值)
    robot.d = 0.5;     % 旋转中心T到绝缘杆末端的水平距离 (需根据实际工况给定具体值)
    robot.gamma3 = deg2rad(60); % 连杆l3与水平轴的夹角为60度 [cite: 40]
end
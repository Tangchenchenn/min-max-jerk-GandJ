function [theta, omega, alpha, jerk] = traj_5th_order(t, dt, TH_start, OM_start, AL_start, TH_end, OM_end, AL_end)
    % 计算五次多项式的6个系数 [cite: 224]
    % 低次项系数由起步状态决定 [cite: 231]
    c0 = TH_start;
    c1 = OM_start;
    c2 = AL_start / 2; % [cite: 232]
    
    % 高次项系数由到达状态决定 [cite: 233]
    c3 = (20*(TH_end - TH_start) - (8*OM_end + 12*OM_start)*dt - (3*AL_start - AL_end)*dt^2) / (2*dt^3); % [cite: 234]
    c4 = (30*(TH_start - TH_end) + (14*OM_end + 16*OM_start)*dt + (3*AL_start - 2*AL_end)*dt^2) / (2*dt^4); % [cite: 235]
    c5 = (12*(TH_end - TH_start) - (6*OM_end + 6*OM_start)*dt - (AL_start - AL_end)*dt^2) / (2*dt^5); % [cite: 236]
    
    % 根据时间 t 计算当前运动学状态
    theta = c0 + c1*t + c2*t^2 + c3*t^3 + c4*t^4 + c5*t^5;       % 角位移 [cite: 223]
    omega = c1 + 2*c2*t + 3*c3*t^2 + 4*c4*t^3 + 5*c5*t^4;        % 角速度 [cite: 226]
    alpha = 2*c2 + 6*c3*t + 12*c4*t^2 + 20*c5*t^3;               % 角加速度 [cite: 227]
    jerk  = 6*c3 + 24*c4*t + 60*c5*t^2;                          % 加加速度 (Jerk) 
end
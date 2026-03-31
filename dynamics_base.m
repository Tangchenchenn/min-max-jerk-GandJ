% function tau_0 = dynamics_base(theta, d_theta, dd_theta_0, partials, dyn_robot, I_base)
function tau_0 = dynamics_base(theta, d_theta, d_theta_0, dd_theta_0, partials, dyn_robot, I_base)
    % 基于文档4.2节拉格朗日法求解基座关节的动力学方程
    
    % 1. 提取参数
    th1 = theta(1); th2 = theta(2); th3 = theta(3); th4 = theta(4); th5 = theta(5);
    d_th1 = d_theta(1); d_th4 = d_theta(2); d_th5 = d_theta(3); % 主动关节角速度
    
    m = dyn_robot.m; ls = dyn_robot.ls; l = dyn_robot.l; J = dyn_robot.J; alpha = dyn_robot.alpha;
    
    % 2. 计算从动关节角速度 (利用之前求得的偏导数矩阵)
    d_th2 = partials.dth2_dth1 * d_th1 + partials.dth2_dth4 * d_th4 + partials.dth2_dth5 * d_th5;
    d_th3 = partials.dth3_dth1 * d_th1 + partials.dth3_dth4 * d_th4 + partials.dth3_dth5 * d_th5;
    
    % 3. 计算各构件质心到回转基座旋转轴的水平距离 Re(r_si) (根据公式99提取实部)
    Re_r = zeros(1, 5);
    Re_r(1) = ls(1) * cos(th1 + alpha(1));
    Re_r(2) = l(1) * cos(th1) + ls(2) * cos(th2 + alpha(2));
    Re_r(3) = l(5) * cos(th5) + l(4) * cos(th4) + ls(3) * cos(th3 + alpha(3));
    Re_r(4) = l(5) * cos(th5) + ls(4) * cos(th4 + alpha(4));
    Re_r(5) = ls(5) * cos(th5 + alpha(5));
    
    % 4. 计算水平距离的时间导数 d(Re(r_si))/dt (根据公式101提取实部)
    d_Re_r = zeros(1, 5);
    d_Re_r(1) = -ls(1) * sin(th1 + alpha(1)) * d_th1;
    d_Re_r(2) = -l(1) * sin(th1) * d_th1 - ls(2) * sin(th2 + alpha(2)) * d_th2;
    d_Re_r(3) = -l(5) * sin(th5) * d_th5 - l(4) * sin(th4) * d_th4 - ls(3) * sin(th3 + alpha(3)) * d_th3;
    d_Re_r(4) = -l(5) * sin(th5) * d_th5 - ls(4) * sin(th4 + alpha(4)) * d_th4;
    d_Re_r(5) = -ls(5) * sin(th5 + alpha(5)) * d_th5;
    
    % 5. 计算基座等效转动惯量 I_eq (M00) (根据公式156)
    % 假设文档中的 Iiy 等于连杆绕自身质心的转动惯量 J (为了简化计算，忽略局部坐标系姿态变换带来的微小影响)
    I_eq = I_base;
    for i = 1:5
        I_eq = I_eq + J(i) + m(i) * Re_r(i)^2;
    end
    
    % 6. 计算科氏力矩系数 C00 (根据公式169)
    C00 = 0;
    for i = 1:5
        C00 = C00 + 2 * m(i) * Re_r(i) * d_Re_r(i);
    end
    
    % 7. 最终基座驱动力矩求解 (根据公式171)
    tau_0 = I_eq * dd_theta_0 + C00 * d_theta_0;
end
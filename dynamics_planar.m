function [J_matrix, G_torque] = dynamics_planar(theta, partials, dyn_robot)
    % 提取参数
    m1 = dyn_robot.m(1); m2 = dyn_robot.m(2); m3 = dyn_robot.m(3); m4 = dyn_robot.m(4); m5 = dyn_robot.m(5);
    ls1=dyn_robot.ls(1); ls2=dyn_robot.ls(2); ls3=dyn_robot.ls(3); ls4=dyn_robot.ls(4); ls5=dyn_robot.ls(5);
    l1 = dyn_robot.l(1); l4 = dyn_robot.l(4); l5 = dyn_robot.l(5);
    J1 = dyn_robot.J(1); J2 = dyn_robot.J(2); J3 = dyn_robot.J(3); J4 = dyn_robot.J(4); J5 = dyn_robot.J(5);
    g = dyn_robot.g;
    
    th1 = theta(1); th2 = theta(2); th3 = theta(3); th4 = theta(4); th5 = theta(5);
    al1 = dyn_robot.alpha(1); al2 = dyn_robot.alpha(2); al3 = dyn_robot.alpha(3); al4 = dyn_robot.alpha(4); al5 = dyn_robot.alpha(5);
    
    % 展开偏导数
    d2_1 = partials.dth2_dth1; d3_1 = partials.dth3_dth1;
    d2_4 = partials.dth2_dth4; d3_4 = partials.dth3_dth4;
    d2_5 = partials.dth2_dth5; d3_5 = partials.dth3_dth5;

    % --- 1. 计算等效转动惯量矩阵元素 (公式 111-116) [cite: 111, 112, 113, 114, 115, 116] ---
    J11 = J1 + m1*ls1^2 + m2*l1^2 + (J2 + m2*ls2^2)*d2_1^2 + (J3 + m3*ls3^2)*d3_1^2 + 2*m2*l1*ls2*d2_1*cos(th2+al2-th1);
    
    J44 = J4 + m3*l4^2 + m4*ls4^2 + (J2 + m2*ls2^2)*d2_4^2 + (J3 + m3*ls3^2)*d3_4^2 + 2*m3*l4*ls3*d3_4*cos(th3+al3-th4);
    
    J55 = J5 + m5*ls5^2 + (m3+m4)*l5^2 + (J2 + m2*ls2^2)*d2_5^2 + (J3 + m3*ls3^2)*d3_5^2 + 2*m3*l5*ls3*d3_5*cos(th3+al3-th5);
    
    J14 = (J2 + m2*ls2^2)*d2_1*d2_4 + (J3 + m3*ls3^2)*d3_1*d3_4 + m2*l1*ls2*d2_4*cos(th2+al2-th1) + m3*l4*ls3*d3_1*cos(th3+al3-th4);
    
    J15 = (J2 + m2*ls2^2)*d2_1*d2_5 + (J3 + m3*ls3^2)*d3_1*d3_5 + m2*l1*ls2*d2_5*cos(th2+al2-th1) + m3*l5*ls3*d3_1*cos(th3+al3-th5);
    
    J45 = (J2 + m2*ls2^2)*d2_4*d2_5 + (J3 + m3*ls3^2)*d3_4*d3_5 + m3*l4*l5*cos(th4-th5) + m4*l5*ls4*cos(th4+al4-th5) + m3*l4*ls3*d3_5*cos(th3+al3-th4) + m3*l5*ls3*d3_4*cos(th3+al3-th5);
    
    % 组装对称矩阵
    J_matrix = [J11, J14, J15;
                J14, J44, J45;
                J15, J45, J55];
                
    % --- 2. 计算主动关节承担机构重力的扭矩 (公式 130-132) [cite: 130, 131, 132] ---
    G1 = g * (m1*ls1*cos(th1+al1) + m2*l1*cos(th1) + m2*ls2*cos(th2+al2)*d2_1 + m3*ls3*cos(th3+al3)*d3_1);
    
    G4 = g * (m2*ls2*cos(th2+al2)*d2_4 + m3*l4*cos(th4) + m3*ls3*cos(th3+al3)*d3_4 + m4*ls4*cos(th4+al4));
    
    G5 = g * (m2*ls2*cos(th2+al2)*d2_5 + m3*l5*cos(th5) + m3*ls3*cos(th3+al3)*d3_5 + m4*l5*cos(th5) + m5*ls5*cos(th5+al5));
    
    G_torque = [G1; G4; G5];
end
function partials = calc_jacobian_partials(theta, dyn_robot)
    % 提取角度和连杆长度以简化表达式
    th1 = theta(1); th2 = theta(2); th3 = theta(3); th4 = theta(4); th5 = theta(5);
    l1 = dyn_robot.l(1); l2 = dyn_robot.l(2); l3 = dyn_robot.l(3); 
    l4 = dyn_robot.l(4); l5 = dyn_robot.l(5);
    
    % 预计算分母，避免重复计算
    den2 = l2 * sin(th3 - th2);
    den3 = l3 * sin(th3 - th2);
    
    % 按照公式求解偏导数 [cite: 95, 96, 97]
    % 对 theta1 的偏导
    partials.dth2_dth1 = (l1 * sin(th1 - th3)) / den2;
    partials.dth3_dth1 = (l1 * sin(th1 - th2)) / den3;
    
    % 对 theta4 的偏导
    partials.dth2_dth4 = (l4 * sin(th3 - th4)) / den2;
    partials.dth3_dth4 = (l4 * sin(th2 - th4)) / den3;
    
    % 对 theta5 的偏导
    partials.dth2_dth5 = (l5 * sin(th3 - th5)) / den2;
    partials.dth3_dth5 = (l5 * sin(th2 - th5)) / den3;
end
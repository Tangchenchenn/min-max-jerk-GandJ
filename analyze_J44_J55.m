%% 分析 J44 与 J55 各项数值贡献
clear; clc;

robot = init_params();
dyn_robot = init_dyn_params();

l1=dyn_robot.l(1); l2=dyn_robot.l(2); l3=dyn_robot.l(3);
l4=dyn_robot.l(4); l5=dyn_robot.l(5);
m1=dyn_robot.m(1); m2=dyn_robot.m(2); m3=dyn_robot.m(3);
m4=dyn_robot.m(4); m5=dyn_robot.m(5);
ls1=dyn_robot.ls(1); ls2=dyn_robot.ls(2); ls3=dyn_robot.ls(3);
ls4=dyn_robot.ls(4); ls5=dyn_robot.ls(5);
J1=dyn_robot.J(1); J2=dyn_robot.J(2); J3=dyn_robot.J(3);
J4=dyn_robot.J(4); J5=dyn_robot.J(5);

wp = [
    -0.7302, 2.4136, 2.0290, 0.2893;
    -0.8540, 2.2156, 1.9337, 0.3803;
    -1.0420, 2.0900, 1.5330, 0.1830;
    -1.0420, 2.0900, 1.5330, 0.1830;
    -0.8540, 2.2156, 1.9337, 0.3803
];

fprintf('====================================================\n');
fprintf('  J44 vs J55 各项数值分析 (沿5个航路点)\n');
fprintf('====================================================\n\n');

fprintf('--- 常数项对比 ---\n');
fprintf('J44 常数项: J4 + m3*l4^2 + m4*ls4^2 = %.4f + %.4f + %.4f = %.4f\n', ...
    J4, m3*l4^2, m4*ls4^2, J4 + m3*l4^2 + m4*ls4^2);
fprintf('J55 常数项: J5 + m5*ls5^2 + (m3+m4)*l5^2 = %.4f + %.4f + %.4f = %.4f\n', ...
    J5, m5*ls5^2, (m3+m4)*l5^2, J5 + m5*ls5^2 + (m3+m4)*l5^2);
fprintf('\n');

coeff_J2 = J2 + m2*ls2^2;
coeff_J3 = J3 + m3*ls3^2;
fprintf('公共系数: (J2+m2*ls2^2) = %.4f,  (J3+m3*ls3^2) = %.4f\n\n', coeff_J2, coeff_J3);

for i = 1:5
    th1 = wp(i,1); th4 = wp(i,3); th5 = wp(i,4);
    
    xA = l1*cos(th1); yA = l1*sin(th1);
    xD = l5*cos(th5); yD = l5*sin(th5);
    xC = xD + l4*cos(th4); yC = yD + l4*sin(th4);
    dAC = sqrt((xC-xA)^2+(yC-yA)^2);
    a = (l2^2 - l3^2 + dAC^2)/(2*dAC);
    P = [xA + a*(xC-xA)/dAC, yA + a*(yC-yA)/dAC];
    h = sqrt(l2^2 - a^2);
    xB = P(1) - h*(yC-yA)/dAC;
    yB = P(2) + h*(xC-xA)/dAC;
    
    th2 = atan2(yB-yA, xB-xA);
    th3 = atan2(yB-yC, xB-xC);
    
    theta = [th1, th2, th3, th4, th5];
    
    den2 = l2*sin(th3-th2);
    den3 = l3*sin(th3-th2);
    
    d2_4 = (l4*sin(th3-th4))/den2;
    d3_4 = (l4*sin(th2-th4))/den3;
    d2_5 = (l5*sin(th3-th5))/den2;
    d3_5 = (l5*sin(th2-th5))/den3;
    
    J44_const = J4 + m3*l4^2 + m4*ls4^2;
    J44_var_d2 = coeff_J2 * d2_4^2;
    J44_var_d3 = coeff_J3 * d3_4^2;
    J44_couple = 2*m3*l4*ls3*d3_4*cos(th3-th4);
    J44_total = J44_const + J44_var_d2 + J44_var_d3 + J44_couple;
    
    J55_const = J5 + m5*ls5^2 + (m3+m4)*l5^2;
    J55_var_d2 = coeff_J2 * d2_5^2;
    J55_var_d3 = coeff_J3 * d3_5^2;
    J55_couple = 2*m3*l5*ls3*d3_5*cos(th3-th5);
    J55_total = J55_const + J55_var_d2 + J55_var_d3 + J55_couple;
    
    fprintf('=== 航路点 P%d: th1=%.2f°, th4=%.2f°, th5=%.2f° ===\n', ...
        i, rad2deg(th1), rad2deg(th4), rad2deg(th5));
    fprintf('  th2=%.2f°, th3=%.2f°\n', rad2deg(th2), rad2deg(th3));
    fprintf('  偏导数:\n');
    fprintf('    dth2/dth4 = %.4f    dth3/dth4 = %.4f\n', d2_4, d3_4);
    fprintf('    dth2/dth5 = %.4f    dth3/dth5 = %.4f\n', d2_5, d3_5);
    fprintf('  --- J44 分项 ---\n');
    fprintf('    常数项:           %.4f\n', J44_const);
    fprintf('    (J2+m2ls2^2)*d2_4^2: %.4f  (d2_4=%.3f, d2_4^2=%.4f)\n', J44_var_d2, d2_4, d2_4^2);
    fprintf('    (J3+m3ls3^2)*d3_4^2: %.4f  (d3_4=%.3f, d3_4^2=%.4f)\n', J44_var_d3, d3_4, d3_4^2);
    fprintf('    耦合项:           %.4f\n', J44_couple);
    fprintf('    ** J44 总计:      %.4f **\n', J44_total);
    fprintf('  --- J55 分项 ---\n');
    fprintf('    常数项:           %.4f\n', J55_const);
    fprintf('    (J2+m2ls2^2)*d2_5^2: %.4f  (d2_5=%.3f, d2_5^2=%.4f)\n', J55_var_d2, d2_5, d2_5^2);
    fprintf('    (J3+m3ls3^2)*d3_5^2: %.4f  (d3_5=%.3f, d3_5^2=%.4f)\n', J55_var_d3, d3_5, d3_5^2);
    fprintf('    耦合项:           %.4f\n', J55_couple);
    fprintf('    ** J55 总计:      %.4f **\n', J55_total);
    fprintf('  => J44 - J55 = %.4f\n\n', J44_total - J55_total);
end

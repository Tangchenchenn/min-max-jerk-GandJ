%% 对比 J11 和 J55 在峰值/谷值时刻的各项贡献
clear; clc;
dyn_robot = init_dyn_params();
l = dyn_robot.l;

coeff_J2 = dyn_robot.J(2) + dyn_robot.m(2)*dyn_robot.ls(2)^2;
coeff_J3 = dyn_robot.J(3) + dyn_robot.m(3)*dyn_robot.ls(3)^2;

wp = [
    2.4136, 2.0290, 0.2893;   % P1: th1, th4, th5
    2.0900, 1.5330, 0.1830;   % P3 (中间点)
];

labels = {"起止点(展开)", "中间点(收拢)"};

for i = 1:2
    th1 = wp(i,1); th4 = wp(i,2); th5 = wp(i,3);

    P_val = l(5)*cos(th5) + l(4)*cos(th4) - l(1)*cos(th1);
    Q_val = l(5)*sin(th5) + l(4)*sin(th4) - l(1)*sin(th1);
    dAC = sqrt(P_val^2 + Q_val^2);
    val2 = (P_val^2+Q_val^2 + l(2)^2 - l(3)^2) / (2*l(2)) / dAC;
    val3 = (l(2)^2 - P_val^2-Q_val^2 - l(3)^2) / (2*l(3)) / dAC;
    th2 = atan2(Q_val, P_val) + acos(val2);
    th3 = atan2(Q_val, P_val) + acos(val3);

    theta_full = [th1, th2, th3, th4, th5];
    partials = calc_jacobian_partials(theta_full, dyn_robot);

    d2_1 = partials.dth2_dth1; d3_1 = partials.dth3_dth1;
    d2_5 = partials.dth2_dth5; d3_5 = partials.dth3_dth5;

    m1=dyn_robot.m(1); m2=dyn_robot.m(2); m3=dyn_robot.m(3);
    m4=dyn_robot.m(4); m5=dyn_robot.m(5);
    ls1=dyn_robot.ls(1); ls2=dyn_robot.ls(2); ls3=dyn_robot.ls(3);
    ls5=dyn_robot.ls(5);
    J1=dyn_robot.J(1); J5=dyn_robot.J(5);

    J11_const = J1 + m1*ls1^2 + m2*l(1)^2;
    J11_d2 = coeff_J2 * d2_1^2;
    J11_d3 = coeff_J3 * d3_1^2;
    J11_coup = 2*m2*l(1)*ls2*d2_1*cos(th2-th1);
    J11_total = J11_const + J11_d2 + J11_d3 + J11_coup;

    J55_const = J5 + m5*ls5^2 + (m3+m4)*l(5)^2;
    J55_d2 = coeff_J2 * d2_5^2;
    J55_d3 = coeff_J3 * d3_5^2;
    J55_coup = 2*m3*l(5)*ls3*d3_5*cos(th3-th5);
    J55_total = J55_const + J55_d2 + J55_d3 + J55_coup;

    fprintf('===== %s: th1=%.1f° th4=%.1f° th5=%.1f° =====\n', ...
        labels{i}, rad2deg(th1), rad2deg(th4), rad2deg(th5));
    fprintf('  th2=%.1f° th3=%.1f°  sin(th3-th2)=%.4f\n', ...
        rad2deg(th2), rad2deg(th3), sin(th3-th2));
    fprintf('\n  --- J11 分项 ---\n');
    fprintf('  常数(J1+m1ls1^2+m2l1^2):   %.4f\n', J11_const);
    fprintf('  J2传递(coeff*d2_1^2):       %.4f  (d2_1=%.3f)\n', J11_d2, d2_1);
    fprintf('  J3传递(coeff*d3_1^2):       %.4f  (d3_1=%.3f, d3_1^2=%.3f)\n', J11_d3, d3_1, d3_1^2);
    fprintf('  耦合项:                     %.4f\n', J11_coup);
    fprintf('  ** J11 = %.4f **\n', J11_total);

    fprintf('\n  --- J55 分项 ---\n');
    fprintf('  常数(J5+m5ls5^2+(m3+m4)l5^2): %.4f\n', J55_const);
    fprintf('  J2传递(coeff*d2_5^2):       %.4f  (d2_5=%.3f)\n', J55_d2, d2_5);
    fprintf('  J3传递(coeff*d3_5^2):       %.4f  (d3_5=%.3f, d3_5^2=%.3f)\n', J55_d3, d3_5, d3_5^2);
    fprintf('  耦合项:                     %.4f\n', J55_coup);
    fprintf('  ** J55 = %.4f **\n', J55_total);

    fprintf('\n  >> J11/J55 = %.2f 倍\n', J11_total/J55_total);
    fprintf('  >> J3传递项: J11的%.4f vs J55的%.4f = %.1f倍\n\n', J11_d3, J55_d3, J11_d3/J55_d3);
end

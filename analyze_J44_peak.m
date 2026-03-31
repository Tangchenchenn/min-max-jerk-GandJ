%% 分析 J44 峰值时刻的偏导数
run('main.m');

fprintf('\n\n============================================\n');
fprintf('   J44 峰值时刻分析\n');
fprintf('============================================\n');

[J44_max, idx_max] = max(J_time_opt(:,3));
[J44_min, idx_min] = min(J_time_opt(:,3));

l = dyn_robot.l;
coeff_J2 = dyn_robot.J(2) + dyn_robot.m(2)*dyn_robot.ls(2)^2;
coeff_J3 = dyn_robot.J(3) + dyn_robot.m(3)*dyn_robot.ls(3)^2;
J4c = dyn_robot.J(4); m3 = dyn_robot.m(3); m4 = dyn_robot.m(4);
l4 = l(4); ls4 = dyn_robot.ls(4); ls3 = dyn_robot.ls(3);
l5 = l(5);

for label_str = {"J44峰值", "J44谷值"}
    if strcmp(label_str{1}, "J44峰值")
        idx = idx_max;
    else
        idx = idx_min;
    end
    
    th1_v = TH_all(idx,2); th4_v = TH_all(idx,3); th5_v = TH_all(idx,4);
    
    P_val = l(5)*cos(th5_v) + l(4)*cos(th4_v) - l(1)*cos(th1_v);
    Q_val = l(5)*sin(th5_v) + l(4)*sin(th4_v) - l(1)*sin(th1_v);
    dAC = sqrt(P_val^2 + Q_val^2);
    val2 = (P_val^2+Q_val^2 + l(2)^2 - l(3)^2) / (2*l(2)) / dAC;
    val3 = (l(2)^2 - P_val^2-Q_val^2 - l(3)^2) / (2*l(3)) / dAC;
    th2_v = atan2(Q_val, P_val) + acos(val2);
    th3_v = atan2(Q_val, P_val) + acos(val3);
    
    theta_full = [th1_v, th2_v, th3_v, th4_v, th5_v];
    partials = calc_jacobian_partials(theta_full, dyn_robot);
    
    d2_4 = partials.dth2_dth4;
    d3_4 = partials.dth3_dth4;
    d2_5 = partials.dth2_dth5;
    d3_5 = partials.dth3_dth5;
    
    J44_const = J4c + m3*l4^2 + m4*ls4^2;
    J44_d2 = coeff_J2 * d2_4^2;
    J44_d3 = coeff_J3 * d3_4^2;
    J44_coup = 2*m3*l4*ls3*d3_4*cos(th3_v-th4_v);
    J44_total = J44_const + J44_d2 + J44_d3 + J44_coup;
    
    J5c = dyn_robot.J(5); m5 = dyn_robot.m(5); ls5 = dyn_robot.ls(5);
    J55_const = J5c + m5*ls5^2 + (m3+m4)*l5^2;
    J55_d2 = coeff_J2 * d2_5^2;
    J55_d3 = coeff_J3 * d3_5^2;
    J55_coup = 2*m3*l5*ls3*d3_5*cos(th3_v-th5_v);
    J55_total = J55_const + J55_d2 + J55_d3 + J55_coup;
    
    fprintf('\n--- %s (t=%.3fs, idx=%d) ---\n', label_str{1}, t_global(idx), idx);
    fprintf('  角度: th1=%.2f° th2=%.2f° th3=%.2f° th4=%.2f° th5=%.2f°\n', ...
        rad2deg(th1_v), rad2deg(th2_v), rad2deg(th3_v), rad2deg(th4_v), rad2deg(th5_v));
    fprintf('  偏导数:\n');
    fprintf('    dth2/dth4=%.4f  dth3/dth4=%.4f  (d3_4^2=%.4f)\n', d2_4, d3_4, d3_4^2);
    fprintf('    dth2/dth5=%.4f  dth3/dth5=%.4f  (d3_5^2=%.4f)\n', d2_5, d3_5, d3_5^2);
    fprintf('  J44 分项:\n');
    fprintf('    常数=%.4f, J2项=%.4f, J3项=%.4f, 耦合=%.4f → J44=%.4f\n', ...
        J44_const, J44_d2, J44_d3, J44_coup, J44_total);
    fprintf('  J55 分项:\n');
    fprintf('    常数=%.4f, J2项=%.4f, J3项=%.4f, 耦合=%.4f → J55=%.4f\n', ...
        J55_const, J55_d2, J55_d3, J55_coup, J55_total);
    fprintf('  ** J44/J55 = %.2f **\n', J44_total/J55_total);
    
    den_check = l(2)*sin(th3_v-th2_v);
    fprintf('  sin(th3-th2) = %.6f (分母因子)\n', sin(th3_v-th2_v));
end

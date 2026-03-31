run('main.m');
fprintf('\n\n========= 时间分配结果 =========\n');
fprintf('五次Jerk最优: dt1=%.4f dt2=%.4f dt3=%.4f dt4=%.4f  总=%.4f\n', T_opt(1), T_opt(2), T_opt(3), T_opt(4), sum(T_opt));
fprintf('普通五次:     dt1=%.4f dt2=%.4f dt3=%.4f dt4=%.4f  总=%.4f\n', T_conv(1), T_conv(2), T_conv(3), T_conv(4), sum(T_conv));
fprintf('三次Jerk最优: dt1=%.4f dt2=%.4f dt3=%.4f dt4=%.4f  总=%.4f\n', T_3rd(1), T_3rd(2), T_3rd(3), T_3rd(4), sum(T_3rd));
fprintf('fmincon五次退出标志: %d, 迭代次数: %d, 目标函数值Fp: %.6f\n', exitflag, output.iterations, fval);
fprintf('fmincon三次退出标志: %d, 迭代次数: %d, 目标函数值Fp: %.6f\n', exitflag_3rd, output_3rd.iterations, fval_3rd);

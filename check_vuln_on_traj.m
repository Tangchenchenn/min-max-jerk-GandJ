run('main.m');

fprintf('\n\n========= 沿实际轨迹的惯量和力矩范围 =========\n');
fprintf('J_time_opt 列: [I_eq, J11, J44, J55]\n\n');

for c = 1:4
    fprintf('第%d列: min=%.4f, max=%.4f\n', c, min(J_time_opt(:,c)), max(J_time_opt(:,c)));
end

fprintf('\n实际传入优化器的权重 w = [%.4f, %.4f, %.4f, %.4f]\n', w(1), w(2), w(3), w(4));
fprintf('论文表格中的权重   = [0.0000, 1.0000, 0.1910, 0.0940]\n\n');

fprintf('论文表格中 J_ii_max = [9.58, 30.14, 6.25, 2.71]\n');
fprintf('实际优化用的 J_ii_max (来自calc_vulnerability): [%.2f, %.2f, %.2f, %.2f]\n', ...
    vuln_results.J_diag_max(1), vuln_results.J_diag_max(2), vuln_results.J_diag_max(3), vuln_results.J_diag_max(4));
fprintf('实际优化用的 tau_hold: [%.2f, %.2f, %.2f, %.2f]\n', ...
    vuln_results.tau_hold(1), vuln_results.tau_hold(2), vuln_results.tau_hold(3), vuln_results.tau_hold(4));

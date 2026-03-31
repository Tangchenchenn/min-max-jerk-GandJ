%% 运行main后检查 J_time_opt 中 J44 和 J55 的实际值
% main.m 在第1128行会生成 J_time_opt, 其列为 [I_eq, J11, J44, J55]

run('main.m');

fprintf('\n\n========= J44 vs J55 实际绘图数据检查 =========\n');
fprintf('J_time_opt 列定义: [I_eq, J11, J44, J55]\n\n');

col3 = J_time_opt(:,3);  % 标注为 J44
col4 = J_time_opt(:,4);  % 标注为 J55

fprintf('第3列(标注J44): min=%.4f, max=%.4f\n', min(col3), max(col3));
fprintf('第4列(标注J55): min=%.4f, max=%.4f\n', min(col4), max(col4));
fprintf('第3列 > 第4列 at any point? %s\n', string(any(col3 > col4)));

fprintf('\n--- 前10个样本 ---\n');
fprintf('%8s %10s %10s\n', 'idx', 'col3(J44)', 'col4(J55)');
for i = 1:10
    fprintf('%8d %10.4f %10.4f\n', i, col3(i), col4(i));
end
fprintf('\n--- 最后10个样本 ---\n');
for i = length(col3)-9:length(col3)
    fprintf('%8d %10.4f %10.4f\n', i, col3(i), col4(i));
end

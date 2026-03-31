%% 运行 main.m 后直接检查 J_time_opt 的第3列和第4列
% 这个脚本必须在 main.m 运行完毕后执行（在同一工作区中）
% 或者我们直接把 main.m 跑一遍

run('main.m');

fprintf('\n\n============================================\n');
fprintf('   J_time_opt 数据检查 (图中等效惯量)\n');
fprintf('============================================\n');
fprintf('列定义: [I_eq(基座), J11(θ₁), J44(θ₄), J55(θ₅)]\n\n');

for c = 1:4
    col_data = J_time_opt(:,c);
    fprintf('第%d列: min=%.4f, max=%.4f\n', c, min(col_data), max(col_data));
end

fprintf('\n第3列(标注J44) vs 第4列(标注J55):\n');
fprintf('  max(col3)=%.4f vs max(col4)=%.4f\n', max(J_time_opt(:,3)), max(J_time_opt(:,4)));
fprintf('  col3 > col4 时间占比: %.1f%%\n', 100*mean(J_time_opt(:,3) > J_time_opt(:,4)));

run('main.m');

fprintf('\n\n========= 加权 Jerk 分析 =========\n');
fprintf('权重 w = [%.4f, %.4f, %.4f, %.4f]\n', w(1), w(2), w(3), w(4));
fprintf('       (θ₀,    θ₁,    θ₄,    θ₅)\n\n');

methods = {'五次Jerk最优', '普通五次', '三次Jerk最优'};
JK_data = {JK_all, JK_conv, JK_3rd};

for m = 1:3
    JK = JK_data{m};
    fprintf('--- %s ---\n', methods{m});
    fprintf('%-8s %10s %10s %12s\n', '关节', 'Jerk峰值', 'w_i', 'w*Jerk²峰值');
    max_weighted = 0;
    for j = 1:4
        jk_peak = max(abs(JK(:,j)));
        wj2_peak = max(w(j) * JK(:,j).^2);
        if wj2_peak > max_weighted, max_weighted = wj2_peak; end
        fprintf('%-8s %10.4f %10.4f %12.6f\n', ['Joint_' num2str(j)], jk_peak, w(j), wj2_peak);
    end
    fprintf('全局 max(w*Jerk²) = %.6f\n\n', max_weighted);
end

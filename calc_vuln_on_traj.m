%% 沿实际轨迹计算脆弱度（取轨迹上的 max）
run('main.m');

tau_max_vec = motor_params.tau_max; % [83, 100, 83, 100]
I_base_val = motor_params.I_base;

N = size(TH_all, 1);
J_diag_all = zeros(N, 4);
G_abs_all = zeros(N, 4);

dyn_robot2 = init_dyn_params();

for ii = 1:N
    th1 = TH_all(ii,2); th4 = TH_all(ii,3); th5 = TH_all(ii,4);
    [J_diag, G_vec, ok] = compute_inertia_at(th1, th4, th5, dyn_robot2, I_base_val);
    if ok
        J_diag_all(ii,:) = J_diag;
        G_abs_all(ii,:) = [0, abs(G_vec(1)), abs(G_vec(2)), abs(G_vec(3))];
    end
end

J_max = max(J_diag_all);
G_hold_max = max(G_abs_all);
tau_net = tau_max_vec - G_hold_max;
V = J_max ./ tau_net;
V_bar = V / max(V);

joint_names = {'基座θ₀', '关节θ₁', '关节θ₄', '关节θ₅'};
fprintf('\n========== 沿轨迹脆弱度 ==========\n');
fprintf('%-10s %10s %10s %10s %10s %8s %8s\n', '关节', 'J_ii_max', 'tau_max', 'tau_hold', 'tau_net', 'V_i', 'V_bar');
for i = 1:4
    fprintf('%-10s %10.2f %10.1f %10.2f %10.2f %8.4f %8.4f\n', ...
        joint_names{i}, J_max(i), tau_max_vec(i), G_hold_max(i), tau_net(i), V(i), V_bar(i));
end
fprintf('\nw (沿轨迹) = [%.4f, %.4f, %.4f, %.4f]\n', V_bar);

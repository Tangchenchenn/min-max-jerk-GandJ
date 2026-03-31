function [J_time, V_time, W_time, Fp_sample] = calc_inertia_along_traj(TH, JK, w_global, p, dyn_robot, tau_max_vec, I_base_val)
% calc_inertia_along_traj  沿轨迹逐时刻计算等效惯量/脆弱度/归一化权重/目标函数采样值
%
% 输入:
%   TH         — N×4 关节角度序列 [θ₀, θ₁, θ₄, θ₅]
%   JK         — N×4 Jerk序列
%   w_global   — 1×4 全局归一化脆弱度权重 (用于目标函数采样值)
%   p          — 极大熵平滑系数
%   dyn_robot  — 动力学参数
%   tau_max_vec — 1×4 电机最大力矩
%   I_base_val — 基座惯量
%
% 输出:
%   J_time     — N×4 惯量对角元素 [I_eq, J11, J44, J55]
%   V_time     — N×4 脆弱度 V_i = J_ii / (tau_max - |tau_hold|)
%   W_time     — N×4 当前时刻归一化权重 (对当前行做max归一化)
%   Fp_sample  — N×4 目标函数采样值 w_i * Jerk_i^2

    N = size(TH, 1);
    J_time    = zeros(N, 4);
    V_time    = zeros(N, 4);
    W_time    = zeros(N, 4);
    Fp_sample = zeros(N, 4);

    for ii = 1:N
        th1 = TH(ii, 2); th4 = TH(ii, 3); th5 = TH(ii, 4);
        [Jd, Gv, ok] = compute_inertia_at(th1, th4, th5, dyn_robot, I_base_val);

        if ok
            J_time(ii, :) = Jd;
            G_hold = [0, abs(Gv(1)), abs(Gv(2)), abs(Gv(3))];
            tau_net = tau_max_vec - G_hold;
            tau_net(tau_net <= 0) = Inf;
            V_time(ii, :) = Jd ./ tau_net;

            V_max = max(V_time(ii, :));
            if V_max > 0
                W_time(ii, :) = V_time(ii, :) / V_max;
            end
        else
            J_time(ii, :) = NaN;
            V_time(ii, :) = NaN;
            W_time(ii, :) = NaN;
        end

        for j = 1:4
            Fp_sample(ii, j) = w_global(j) * JK(ii, j)^2;
        end
    end
end

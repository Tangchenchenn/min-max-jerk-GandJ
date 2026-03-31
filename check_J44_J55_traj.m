%% 沿完整轨迹检查 J44 和 J55 的范围
clear; clc;
robot = init_params();
dyn_robot = init_dyn_params();

wp_angles = [
    -0.7302, 2.4136, 2.0290, 0.2893;
    -0.8540, 2.2156, 1.9337, 0.3803;
    -1.0420, 2.0900, 1.5330, 0.1830;
    -1.0420, 2.0900, 1.5330, 0.1830;
    -0.8540, 2.2156, 1.9337, 0.3803
];

T_opt = [2.57, 2.71, 2.56, 2.72];
motor_params.tau_max = [83.0, 100.0, 83.0, 100.0];
motor_params.I_base = 2.5;

N_seg = 4;
dt = 0.01;

load_5th = exist('traj_5th_order','file');

TH_all = []; t_global = [];
current_t = 0;
for seg = 1:N_seg
    t_seg = 0:dt:T_opt(seg);
    th_seg = zeros(length(t_seg), 4);
    for j = 1:4
        for kk = 1:length(t_seg)
            [th_seg(kk,j), ~, ~, ~] = traj_5th_order(t_seg(kk), T_opt(seg), ...
                wp_angles(seg, j), wp_angles(seg+1, j), 0, 0, 0, 0);
        end
    end
    TH_all = [TH_all; th_seg];
    t_global = [t_global, current_t + t_seg];
    current_t = current_t + T_opt(seg);
end

N = size(TH_all, 1);
J44_arr = zeros(N,1);
J55_arr = zeros(N,1);

for ii = 1:N
    th1 = TH_all(ii,2); th4 = TH_all(ii,3); th5 = TH_all(ii,4);
    [J_diag, ~, ok] = compute_inertia_at(th1, th4, th5, dyn_robot, motor_params.I_base);
    if ok
        J44_arr(ii) = J_diag(3);
        J55_arr(ii) = J_diag(4);
    else
        J44_arr(ii) = NaN;
        J55_arr(ii) = NaN;
    end
end

valid = ~isnan(J44_arr);
J44v = J44_arr(valid); J55v = J55_arr(valid);
fprintf('沿五次Jerk最优轨迹的完整范围:\n');
fprintf('  J44: min=%.4f, max=%.4f, range=%.4f\n', min(J44v), max(J44v), max(J44v)-min(J44v));
fprintf('  J55: min=%.4f, max=%.4f, range=%.4f\n', min(J55v), max(J55v), max(J55v)-min(J55v));
fprintf('  J44 > J55 at any point? %s\n', string(any(J44v > J55v)));
fprintf('  max(J44) > max(J55)? %s\n', string(max(J44v) > max(J55v)));

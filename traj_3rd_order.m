% function [theta, omega, alpha, jerk] = traj_3rd_order(t, dt, TH_start, OM_start, TH_end, OM_end)
%     % 三次多项式插值: theta(t) = c0 + c1*t + c2*t^2 + c3*t^3
%     % 由起止位置和速度确定 4 个系数
%     c0 = TH_start;
%     c1 = OM_start;
%     c2 = (3*(TH_end - TH_start) - (2*OM_start + OM_end)*dt) / dt^2;
%     c3 = (2*(TH_start - TH_end) + (OM_start + OM_end)*dt) / dt^3;
% 
%     theta = c0 + c1*t + c2*t^2 + c3*t^3;
%     omega = c1 + 2*c2*t + 3*c3*t^2;
%     alpha = 2*c2 + 6*c3*t;
%     jerk  = 6*c3;
% end
function [theta, omega, alpha, jerk] = traj_3rd_order(t, dt, TH_start, OM_start, TH_end, OM_end)
    % 三次多项式插值: theta(t) = c0 + c1*t + c2*t^2 + c3*t^3
    % 由起止位置和速度确定 4 个系数
    c0 = TH_start;
    c1 = OM_start;
    c2 = (3*(TH_end - TH_start) - (2*OM_start + OM_end)*dt) / dt^2;
    c3 = (2*(TH_start - TH_end) + (OM_start + OM_end)*dt) / dt^3;

    theta = c0 + c1*t + c2*t^2 + c3*t^3;
    omega = c1 + 2*c2*t + 3*c3*t^2;
    alpha = 2*c2 + 6*c3*t;
    
    % 【修改点】：增加 ones(size(t)) 保证在输入时间向量 t 时，jerk 维度能与 t 匹配
    jerk  = 6*c3 * ones(size(t));
end
run('main.m');

l = dyn_robot.l;
N = size(TH_all,1);
sin_vals = zeros(N,1);
for ii = 1:N
    th1 = TH_all(ii,2); th4 = TH_all(ii,3); th5 = TH_all(ii,4);
    P_val = l(5)*cos(th5) + l(4)*cos(th4) - l(1)*cos(th1);
    Q_val = l(5)*sin(th5) + l(4)*sin(th4) - l(1)*sin(th1);
    dAC = sqrt(P_val^2 + Q_val^2);
    val2 = (P_val^2+Q_val^2 + l(2)^2 - l(3)^2) / (2*l(2)) / dAC;
    val3 = (l(2)^2 - P_val^2-Q_val^2 - l(3)^2) / (2*l(3)) / dAC;
    th2 = atan2(Q_val, P_val) + acos(val2);
    th3 = atan2(Q_val, P_val) + acos(val3);
    sin_vals(ii) = abs(sin(th3 - th2));
end
fprintf('\n沿轨迹 sin(th3-th2): min=%.4f, max=%.4f\n', min(sin_vals), max(sin_vals));

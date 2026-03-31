% debug_torque_jump.m
% 诊断力矩变化率跳变的来源：分解 M*alpha 和 G 两部分
clear; clc; close all;

robot = init_params();
dyn_robot = init_dyn_params();
motor_params.tau_max = [83.0, 100.0, 83.0, 100.0];
motor_params.I_base = 2.0;
p = 50;
num_waypoints = 5; num_active_joints = 4; num_segments = 4; num_mid = 3;
R_traj = 0.361; theta_max = deg2rad(142); T_air_max = 10.8; R_safe = 0.308;

P_O = zeros(num_waypoints, 3);
for i = 1:num_waypoints
    angle_i = theta_max * (i/2 - 3/2);
    P_O(i,1) = R_traj*cos(angle_i); P_O(i,2) = R_traj*sin(angle_i);
end
T_O_to_W = [-1,0,0,1.35; 0,-1,0,0; 0,0,1,1.80; 0,0,0,1];
P_W = zeros(num_waypoints,3);
for i=1:num_waypoints, h=T_O_to_W*[P_O(i,:)';1]; P_W(i,:)=h(1:3)'; end

joint_angles = zeros(num_waypoints, 4);
for i=1:num_waypoints
    [t0,t1,t4,t5]=IK_deicing(P_W(i,1),P_W(i,2),P_W(i,3),robot);
    joint_angles(i,:)=[t0,t1,t4,t5];
end

% 运行一次优化 (脆弱度加权)
T_init_each = T_air_max/num_segments;
T_init = T_init_each*ones(1,num_segments);
t_wp_init = [0,cumsum(T_init)];
omega_init = zeros(num_waypoints,4); alpha_init = zeros(num_waypoints,4);
for j=1:4
    pp_i = csape(t_wp_init, joint_angles(:,j)', 'variational');
    pd1 = fnder(pp_i,1); pd2 = fnder(pp_i,2);
    for m=1:3, omega_init(m+1,j)=fnval(pd1,t_wp_init(m+1)); alpha_init(m+1,j)=fnval(pd2,t_wp_init(m+1)); end
end

J_diag_traj=[]; G_abs_traj=[];
for seg=1:num_segments
    t_seg=0:0.02:T_init(seg);
    if t_seg(end)<T_init(seg), t_seg=[t_seg,T_init(seg)]; end
    for ki=1:length(t_seg)
        th_t=zeros(1,4);
        for jj=1:4
            th_t(jj)=traj_5th_order(t_seg(ki),T_init(seg),...
                joint_angles(seg,jj),omega_init(seg,jj),alpha_init(seg,jj),...
                joint_angles(seg+1,jj),omega_init(seg+1,jj),alpha_init(seg+1,jj));
        end
        [Jd,Gv,ok]=compute_inertia_at(th_t(2),th_t(3),th_t(4),dyn_robot,motor_params.I_base);
        if ok, J_diag_traj(end+1,:)=Jd; G_abs_traj(end+1,:)=[0,abs(Gv(1)),abs(Gv(2)),abs(Gv(3))]; end
    end
end
J_max=max(J_diag_traj); tau_hold=max(G_abs_traj);
V_traj=J_max./(motor_params.tau_max-tau_hold); w=V_traj/max(V_traj);

T0_each=T_air_max/4*0.6; T0=T0_each*ones(1,4);
omega0_mid=zeros(3,4); alpha0_mid=zeros(3,4);
for m=1:3, omega0_mid(m,:)=0.5*((joint_angles(m+1,:)-joint_angles(m,:))/T0_each+(joint_angles(m+2,:)-joint_angles(m+1,:))/T0_each); end
mid_init=[];
for m=1:3, mid_init=[mid_init, omega0_mid(m,:), alpha0_mid(m,:)]; end
x0=[T0, mid_init];
lb=[0.2*ones(1,4), repmat([-5,-5,-5,-5,-20,-20,-20,-20],1,3)];
ub=[T_air_max*ones(1,4), repmat([5,5,5,5,20,20,20,20],1,3)];
A_lin=[ones(1,4),zeros(1,24)]; b_lin=T_air_max;
nonlcon=@(x)nonlcon_deicing(x,joint_angles,robot,R_safe,4);
opts=optimoptions('fmincon','Algorithm','sqp','Display','none','MaxIterations',500,'MaxFunctionEvaluations',50000);
obj1=@(x)obj_jerk_entropy(x,joint_angles,w,p,4);
[x1,~,~]=fmincon(obj1,x0,A_lin,b_lin,[],[],lb,ub,nonlcon,opts);
T_opt=x1(1:4);

mid1=x1(5:end);
omega1=zeros(5,4); alpha1=zeros(5,4);
for m=1:3, base=(m-1)*8; omega1(m+1,:)=mid1(base+1:base+4); alpha1(m+1,:)=mid1(base+5:base+8); end
for i=1:5, wp1(i).theta=joint_angles(i,:); wp1(i).omega=omega1(i,:); wp1(i).alpha=alpha1(i,:); end

%% 采样并分解力矩
t_step = 0.005;
l_vec = dyn_robot.l;
t_g=[]; TAU_total=[]; TAU_inertia=[]; TAU_grav=[]; PARTIALS_d21=[];
current_t=0;
for seg=1:4
    dt=T_opt(seg);
    t_seq=0:t_step:dt;
    n_pts=length(t_seq);
    if seg<4, n_pts=n_pts-1; end
    for idx=1:n_pts
        t=t_seq(idx);
        t_g(end+1)=current_t+t;
        th_t=zeros(1,4); om_t=zeros(1,4); al_t=zeros(1,4);
        for j=1:4
            [th_t(j),om_t(j),al_t(j),~]=traj_5th_order(t,dt,...
                wp1(seg).theta(j),wp1(seg).omega(j),wp1(seg).alpha(j),...
                wp1(seg+1).theta(j),wp1(seg+1).omega(j),wp1(seg+1).alpha(j));
        end
        th1=th_t(2); th4=th_t(3); th5=th_t(4);
        P_val=l_vec(5)*cos(th5)+l_vec(4)*cos(th4)-l_vec(1)*cos(th1);
        Q_val=l_vec(5)*sin(th5)+l_vec(4)*sin(th4)-l_vec(1)*sin(th1);
        U_val=P_val^2+Q_val^2; dAC=sqrt(U_val);
        v2=max(min((U_val+l_vec(2)^2-l_vec(3)^2)/(2*l_vec(2)*dAC),1),-1);
        v3=max(min((l_vec(2)^2-U_val-l_vec(3)^2)/(2*l_vec(3)*dAC),1),-1);
        th2=atan2(Q_val,P_val)+acos(v2);
        th3=atan2(Q_val,P_val)+acos(v3);
        theta_full=[th1,th2,th3,th4,th5];
        partials=calc_jacobian_partials(theta_full,dyn_robot);
        [J_mat,G_torque]=dynamics_planar(theta_full,partials,dyn_robot);
        tau_0=dynamics_base(theta_full,[om_t(2),om_t(3),om_t(4)],om_t(1),al_t(1),partials,dyn_robot,motor_params.I_base);
        q_dd=[al_t(2);al_t(3);al_t(4)];
        tau_M = J_mat*q_dd;
        TAU_total(end+1,:)=[tau_0, tau_M(1)+G_torque(1), tau_M(2)+G_torque(2), tau_M(3)+G_torque(3)];
        TAU_inertia(end+1,:)=[tau_0, tau_M(1), tau_M(2), tau_M(3)];
        TAU_grav(end+1,:)=[0, G_torque(1), G_torque(2), G_torque(3)];
        PARTIALS_d21(end+1)=partials.dth2_dth1;
    end
    current_t=current_t+dt;
end

%% 绘图
t_wp=[0,cumsum(T_opt)];

figure('Position',[50,50,1200,900],'Color','w');

% 偏导数 dth2/dth1 沿轨迹的变化
subplot(4,1,1); plot(t_g, PARTIALS_d21, 'b-', 'LineWidth', 1.5); grid on;
for kk=1:length(t_wp), xline(t_wp(kk),':','Color',[0.7 0.7 0.7]); end
ylabel('\partial\theta_2/\partial\theta_1'); title('从动关节偏导数沿轨迹变化');

% 惯性力矩分量
subplot(4,1,2); hold on; grid on;
plot(t_g, TAU_inertia(:,2), 'r-', 'LineWidth', 1.5);
plot(t_g, TAU_inertia(:,3), 'g-', 'LineWidth', 1.5);
plot(t_g, TAU_inertia(:,4), 'b-', 'LineWidth', 1.5);
for kk=1:length(t_wp), xline(t_wp(kk),':','Color',[0.7 0.7 0.7]); end
ylabel('M\cdot\alpha (N\cdotm)'); title('惯性力矩分量 M\cdot\ddotq');
legend('\tau_1^{inertia}','\tau_4^{inertia}','\tau_5^{inertia}');

% 惯性力矩变化率
cdiff=@(X,dt) [(X(2,:)-X(1,:))/dt; (X(3:end,:)-X(1:end-2,:))/(2*dt); (X(end,:)-X(end-1,:))/dt];
dTAU_I = cdiff(TAU_inertia, t_step);
dTAU_G = cdiff(TAU_grav, t_step);
subplot(4,1,3); hold on; grid on;
plot(t_g, dTAU_I(:,2), 'r-', 'LineWidth', 1.5);
plot(t_g, dTAU_G(:,2), 'r--', 'LineWidth', 1.0);
for kk=1:length(t_wp), xline(t_wp(kk),':','Color',[0.7 0.7 0.7]); end
ylabel('d\tau_1/dt (N\cdotm/s)'); title('\tau_1 力矩变化率分解: 惯性 vs 重力');
legend('d(M\cdot\alpha)/dt','dG/dt');

subplot(4,1,4); hold on; grid on;
dTAU_T = cdiff(TAU_total, t_step);
plot(t_g, dTAU_T(:,2), 'b-', 'LineWidth', 1.5);
for kk=1:length(t_wp), xline(t_wp(kk),':','Color',[0.7 0.7 0.7]); end
ylabel('d\tau_1/dt (N\cdotm/s)'); title('\tau_1 总力矩变化率');
xlabel('时间 t (s)');

exportgraphics(gcf, 'paper_figs/debug_torque_decomp.png', 'Resolution', 300);
fprintf('诊断图已保存\n');

% 输出途径点附近的偏导数变化
for wp_idx = 2:4
    tw = t_wp(wp_idx);
    mask = abs(t_g - tw) < 0.05;
    idx_near = find(mask);
    if ~isempty(idx_near)
        fprintf('\n途径点 P%d (t=%.3fs) 附近:\n', wp_idx, tw);
        fprintf('  dth2/dth1 范围: [%.6f, %.6f], 变化量: %.6f\n', ...
            min(PARTIALS_d21(idx_near)), max(PARTIALS_d21(idx_near)), ...
            max(PARTIALS_d21(idx_near))-min(PARTIALS_d21(idx_near)));
        fprintf('  tau_inertia_1 范围: [%.6f, %.6f]\n', min(TAU_inertia(idx_near,2)), max(TAU_inertia(idx_near,2)));
    end
end

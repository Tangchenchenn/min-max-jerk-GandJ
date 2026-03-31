function animate_deicing_robot(TH_all, robot, XYZ_all, t_step)
    % 机械臂三维运动学动画可视化
    % 自动读取轨迹数据并生成连续动画，支持保存为 MP4 视频
    
    % --- 1. 初始化图形窗口 ---
    fig = figure('Name', '除冰机器人运动动画', 'Position', [100, 100, 1000, 800]);
    ax = axes('Parent', fig);
    hold(ax, 'on'); grid(ax, 'on'); view(ax, 35, 30);
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    axis equal;
    
    % 设置坐标轴显示范围 (可根据实际工作空间调整)
    axis([-1.5 1.5 -1.5 1.5 0 2.5]);
    title('基于极小极大化 Jerk 最优轨迹的连续除冰运动');

    % --- 2. 初始化绘图句柄 ---
    % 定义各连杆的颜色和线宽
    lw_link = 3; 
    ms_joint = 6;
    
    % 并联机构连杆
    h_OA = plot3(0,0,0, 'b-', 'LineWidth', lw_link, 'Marker', 'o', 'MarkerSize', ms_joint, 'MarkerFaceColor', 'b');
    h_AB = plot3(0,0,0, 'g-', 'LineWidth', lw_link, 'Marker', 'o', 'MarkerSize', ms_joint, 'MarkerFaceColor', 'g');
    h_OD = plot3(0,0,0, 'm-', 'LineWidth', lw_link, 'Marker', 'o', 'MarkerSize', ms_joint, 'MarkerFaceColor', 'm');
    h_DC = plot3(0,0,0, 'k-', 'LineWidth', lw_link, 'Marker', 'o', 'MarkerSize', ms_joint, 'MarkerFaceColor', 'k');
    h_CB = plot3(0,0,0, 'c-', 'LineWidth', lw_link, 'Marker', 'o', 'MarkerSize', ms_joint, 'MarkerFaceColor', 'c');
    
    % 绝缘杆 (用醒目的红色粗线表示)
    h_rod = plot3(0,0,0, 'r-', 'LineWidth', 5, 'Marker', 'square', 'MarkerSize', 8, 'MarkerFaceColor', 'y');
    
    % 末端 T 点扫掠的实际轨迹线
    h_traj = plot3(XYZ_all(1,1), XYZ_all(1,2), XYZ_all(1,3), 'r--', 'LineWidth', 1.5);
    
    % 绘制基座旋转中心参考线
    plot3([0 0], [0 0], [0 0.5], 'k-.', 'LineWidth', 1);

    % --- 3. 准备视频录制 (可选) ---
    % 默认生成名为 'Robot_Animation.mp4' 的视频文件
    video_filename = 'Robot_Animation.mp4';
    v = VideoWriter(video_filename, 'MPEG-4');
    v.FrameRate = 1 / t_step; % 使视频播放速度与真实物理时间一致
    open(v);

    % --- 4. 逐帧更新动画 ---
    num_frames = size(TH_all, 1);
    
    % 记录历史轨迹点用于画线
    traj_x = zeros(1, num_frames);
    traj_y = zeros(1, num_frames);
    traj_z = zeros(1, num_frames);

    disp('开始渲染动画并录制视频...');
    
    for i = 1:num_frames
        % 提取当前时刻的 4 个主动关节角
        th0 = TH_all(i, 1);
        th1 = TH_all(i, 2);
        th4 = TH_all(i, 3);
        th5 = TH_all(i, 4);

        % (1) 在局部 2D 平面计算各个铰链点的坐标 (O, A, D, C)
        xA = robot.l1 * cos(th1);  yA = robot.l1 * sin(th1);
        xD = robot.l5 * cos(th5);  yD = robot.l5 * sin(th5);
        xC = xD + robot.l4 * cos(th4);  yC = yD + robot.l4 * sin(th4);

        % 计算 B 点坐标 (双圆交点法)
        dAC = sqrt((xC - xA)^2 + (yC - yA)^2);
        a = (robot.l2^2 - robot.l3^2 + dAC^2) / (2 * dAC);
        xP = xA + a * (xC - xA) / dAC;
        yP = yA + a * (yC - yA) / dAC;
        h = sqrt(robot.l2^2 - a^2);
        xB = xP - h * (yC - yA) / dAC;
        yB = yP + h * (xC - xA) / dAC;

        % (2) 映射到世界 3D 坐标系 (随基座 th0 旋转)
        pts_x_local = [0, xA, xB, xC, xD];
        pts_y_local = [0, yA, yB, yC, yD];
        
        % 按照正运动学公式转换
        pts_X = -pts_x_local * cos(th0);
        pts_Y = -pts_x_local * sin(th0);
        pts_Z = pts_y_local;

        % (3) 计算绝缘杆末端 T 点坐标
        XT = pts_X(3) + (robot.d + robot.l_rod * cos(robot.gamma3)) * cos(th0);
        YT = pts_Y(3) + (robot.d + robot.l_rod * cos(robot.gamma3)) * sin(th0);
        ZT = pts_Z(3) + robot.l_rod * sin(robot.gamma3);
        
        traj_x(i) = XT; traj_y(i) = YT; traj_z(i) = ZT;

        % (4) 更新各个图元的绘图数据
        set(h_OA, 'XData', [pts_X(1), pts_X(2)], 'YData', [pts_Y(1), pts_Y(2)], 'ZData', [pts_Z(1), pts_Z(2)]);
        set(h_AB, 'XData', [pts_X(2), pts_X(3)], 'YData', [pts_Y(2), pts_Y(3)], 'ZData', [pts_Z(2), pts_Z(3)]);
        set(h_OD, 'XData', [pts_X(1), pts_X(5)], 'YData', [pts_Y(1), pts_Y(5)], 'ZData', [pts_Z(1), pts_Z(5)]);
        set(h_DC, 'XData', [pts_X(5), pts_X(4)], 'YData', [pts_Y(5), pts_Y(4)], 'ZData', [pts_Z(5), pts_Z(4)]);
        set(h_CB, 'XData', [pts_X(4), pts_X(3)], 'YData', [pts_Y(4), pts_Y(3)], 'ZData', [pts_Z(4), pts_Z(3)]);
        
        % 绘制绝缘杆 (从把持点 B 到 工作点 T)
        set(h_rod, 'XData', [pts_X(3), XT], 'YData', [pts_Y(3), YT], 'ZData', [pts_Z(3), ZT]);
        
        % 更新轨迹尾迹
        set(h_traj, 'XData', traj_x(1:i), 'YData', traj_y(1:i), 'ZData', traj_z(1:i));

        % 刷新画布并捕获当前帧
        drawnow;
        frame = getframe(fig);
        writeVideo(v, frame);
    end

    close(v);
    disp(['动画渲染完成！已保存为当前目录下的: ', video_filename]);
end
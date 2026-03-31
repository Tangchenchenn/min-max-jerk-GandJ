robot = init_params();
dyn_robot = init_dyn_params();
motor_params.tau_max = [83.0, 100.0, 83.0, 100.0];
motor_params.I_base = 2.0;
[V_raw, w, results] = calc_vulnerability(robot, dyn_robot, motor_params, true);
fprintf('\n实际传入优化器的 w = [%.4f, %.4f, %.4f, %.4f]\n', w(1), w(2), w(3), w(4));

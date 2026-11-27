function physics = config_physics()

    %% 电机参数

    physics.T_peak = 7.0;       % 峰值转矩 N*m
    physics.T_stall = 13.4;      % 堵转转矩 N*m

    physics.n_max = 200;        % 最大转速 rpm

    physics.w_max = physics.n_max * 2 * pi / 60;

    % 转动惯量
    physics.J0 = 0.02;          % 标称惯量
    physics.J_real = 0.02;      % 实际惯量

    % 摩擦参数
    physics.T_c = 0;            % 库仑摩擦
    physics.b_visc = 0;         % 粘滞摩擦

   % 扰动参数
    physics.d_amp = 1.5;        % 扰动峰值 N*m

    % 控制器使用的推导参数
    physics.a_max = (physics.T_peak - physics.T_c) / physics.J0;

    physics.d_acc = physics.d_amp / physics.J0;

end
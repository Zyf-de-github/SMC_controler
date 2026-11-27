function sim = config_simulation()

    % 仿真基础参数
    sim.T = 10;          % 仿真总时间
    sim.dt = 0.001;     % 仿真步长

    % 时间序列
    sim.N = round(sim.T / sim.dt);

    sim.time = (0:sim.N-1) * sim.dt;

end
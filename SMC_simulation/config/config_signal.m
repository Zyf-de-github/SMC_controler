function signal = config_signal()

    % 参考轨迹开关


    % 0: 无激励
    % 1: 正弦连续信号
    % 2: 正弦阶跃信号
    % 3: 变频变幅阶跃信号
    % 4: 方波阶跃测试信号
    % 5: 高频方波测试信号
    signal.track_type =5;

    % 外部扰动开关
    signal.disturbance_enable = 1;

    % 滤波器开关
    signal.filter_enable = 0;

end
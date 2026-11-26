function f_dist = generate_disturbance(t, sim, signal)
%GENERATE_DISTURBANCE 外部扰动力生成
%
% 输入：
%   t      当前仿真时间
%   sim    仿真参数结构体，使用 sim.T
%   signal 信号参数结构体，使用 signal.disturbance_enable
%
% 输出：
%   f_dist 当前时刻的外部扰动力矩，单位 N*m
%
% 扰动逻辑严格迁移自原 HON.m 中的 func_force()
    
    T = sim.T;
    switch_force = signal.disturbance_enable;
    
    if switch_force == 0
    
        % 关闭外部扰动
        f_dist = 0;
    
    else
    
        % 原始分段扰动力矩
        seg = [-0.25, 0.50, -0.75, 1.00, -1.25];
    
        idx = min(5, floor(t/(T/5)) + 1);
    
        f_dist = seg(idx) + 0.25*sin(20*t);
    
    end

end
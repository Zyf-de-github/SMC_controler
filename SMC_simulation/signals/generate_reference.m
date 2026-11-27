function exp_pos = generate_reference(t, sim, signal)
%GENERATE_REFERENCE 参考轨迹生成
%
% 输入：
%   t      当前仿真时间
%   sim    仿真参数结构体，使用 sim.T
%   signal 信号参数结构体，使用 signal.track_type
%
% 输出：
%   exp_pos  当前时刻的参考位置
%
% 轨迹逻辑严格迁移自原 HON.m 中的 func_track()

T = sim.T;
switch_track = signal.track_type;

if switch_track == 1

    % 1：正弦连续信号
    exp_pos = 0.2*sin(t) + 0.2*sin(t*2) + 0.2*sin(t*3);

elseif switch_track == 2

    % 2：正弦阶跃信号
    period = 1;
    range = 0.2;

    t_mod = mod(t + period/2, period) - period/2;
    exp_pos = range * sin(pi * t_mod / period);

elseif switch_track == 3

    % 3：变频变幅阶跃信号
    if t <= T/5
        period = 1/3;
        range = 0.2;

    elseif T/5 < t && t <= 2*T/5
        period = 2/3;
        range = 0.4;

    elseif 2*T/5 < t && t <= 3*T/5
        period = 1/3;
        range = 0.2;

    elseif 3*T/5 < t && t <= 4*T/5
        period = 2/3;
        range = 0.4;

    else
        period = 1/3;
        range = 0.2;
    end

    t_mod = mod(t + period/2, period) - period/2;
    exp_pos = range * sin(pi * t_mod / period);

elseif switch_track == 4

    % 4：方波阶跃测试信号
    % 专用于收敛时间统计
    step_times = [T/8, 2*T/8, 3*T/8, 4*T/8, ...
                  5*T/8, 6*T/8, 7*T/8, T];

    step_vals = [0.2, 0.0, 0.2, 0.0, ...
                 0.2, 0.0, 0.2, 0.0];

    exp_pos = 0;

    for i = 1:numel(step_times)
        if t >= step_times(i)
            exp_pos = step_vals(i);
        end
    end

else

    % 0 或其他未定义模式：关闭激励
    exp_pos = 0;

end

end
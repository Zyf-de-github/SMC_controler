
function metrics = evaluate_performance(data)
% EVALUATE_PERFORMANCE
% 仿真性能评价模块
%
% 输入：
%   data.time       仿真时间
%   data.ref_pos    原始参考位置
%   data.pos        实际位置
%   data.u          控制器加速度指令
%   data.tau        实际输出转矩
%   data.tau_limit  转矩限幅
%
% 输出：
%   metrics         性能评价指标结构体

    %% 1. 输入检查

    required_fields = { ...
        'time', 'ref_pos', 'pos', ...
        'u', 'tau', 'tau_limit'};

    for i = 1:numel(required_fields)
        if ~isfield(data, required_fields{i})
            error('性能评价缺少必要数据字段：%s', ...
                required_fields{i});
        end
    end

    time = data.time(:);
    ref_pos = data.ref_pos(:);
    pos = data.pos(:);
    u = data.u(:);
    tau = data.tau(:);
    tau_limit = data.tau_limit(:);

    N = numel(time);

    if N < 2
        error('仿真数据点不足，至少需要两个数据点。');
    end

    if any([numel(ref_pos), numel(pos), ...
            numel(u), numel(tau), numel(tau_limit)] ~= N)
        error('输入数据长度不一致，请检查 main.m 中的数据记录。');
    end

    if any(~isfinite([time; ref_pos; pos; u; tau; tau_limit]))
        error('输入数据存在 NaN 或 Inf，无法进行完整评价。');
    end

    if any(diff(time) <= 0)
        error('仿真时间必须严格递增。');
    end

    %% 2. 基础数据

    error_pos = pos - ref_pos;

    %% 3. 位置跟踪性能

    metrics.RMSE = sqrt(mean(error_pos.^2));

    metrics.MAE = mean(abs(error_pos));

    %% 5. 转矩饱和率
    
    % 判断实际转矩是否达到当前时刻的限幅
    valid_idx = tau_limit > 0;
    
    if any(valid_idx)
    
        torque_margin = abs(tau_limit(valid_idx)) - abs(tau(valid_idx));
    
        % 采用相对容差判断是否达到限幅
        tolerance = 1e-6 .* max(1, abs(tau_limit(valid_idx)));
    
        saturation_idx = torque_margin <= tolerance;
    
        metrics.SaturationRatio = mean(saturation_idx) * 100;
    
        % 额外统计距离限幅较近的样本
        near_saturation_idx = ...
            abs(tau(valid_idx)) >= ...
            0.95 .* abs(tau_limit(valid_idx));
    
        metrics.NearSaturationRatio = ...
            mean(near_saturation_idx) * 100;
    
    else
    
        metrics.SaturationRatio = NaN;
        metrics.NearSaturationRatio = NaN;
    
        warning('转矩限幅数据无效，无法计算饱和率。');
    
    end

    %% 6. 基础统计信息

    metrics.SimulationTime = time(end) - time(1);

    metrics.SampleCount = N;

    metrics.MeanAbsTorque = mean(abs(tau));

    metrics.MaxAbsTorque = max(abs(tau));

end

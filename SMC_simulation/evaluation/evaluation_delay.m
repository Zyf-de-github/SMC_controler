function delay_sec = evaluation_delay(ref, sig, dt)
% evaluation_delay 计算参考信号与实际信号之间的时延（互相关法）
%
% 输入:
%   ref       - 参考信号（列/行向量，弧度或任意物理量）
%   sig       - 实际信号（与 ref 等长）
%   dt        - 采样间隔（秒），标量
%   show_plot - 逻辑开关：true 显示互相关图像，false 只返回时延（可选，默认 false）
%
% 输出:
%   delay_sec - 时延（秒）。正= sig 滞后于 ref，负= sig 超前于 ref


    % ---- 参数默认值 ----
    show_plot = 0;

    % ---- 输入整理 ----
    ref = ref(:);
    sig = sig(:);
    if numel(ref) ~= numel(sig)
        error('ref 与 sig 长度必须一致（当前 %d vs %d）', numel(ref), numel(sig));
    end
    N = numel(ref);

    % ---- 去均值，避免直流分量主导互相关 ----
    ref = ref - mean(ref);
    sig = sig - mean(sig);

    % ---- 互相关（归一化）----
    [R, lags] = xcorr(sig, ref, 'coeff');

    % ---- 找峰值 ----
    [~, idx] = max(abs(R));
    lag_samples = lags(idx);

    % ---- 抛物线插值提升亚采样精度 ----
    sub = 0;
    if idx > 1 && idx < numel(R)
        y1 = abs(R(idx-1));
        y2 = abs(R(idx));
        y3 = abs(R(idx+1));
        denom = y1 - 2*y2 + y3;
        if abs(denom) > eps
            sub = 0.5 * (y1 - y3) / denom;   % 亚样本偏移 [-0.5, 0.5]
        end
    end

    delay_sec = (lag_samples + sub) * dt;

    % ---- 可选绘图 ----
    if show_plot == 1
        tlag = lags * dt;
        half_win = 1.0;                          % 左右窗口 1 s
        mask = abs(tlag - delay_sec) <= half_win; % 以峰值为中心截取
        if ~any(mask)                            % 极端情况兜底
            mask = true(size(tlag));
        end

        figure;
        plot(tlag(mask), R(mask), 'b-', 'LineWidth', 1.2); hold on;
        % 峰值点（插值后位置）
        plot(delay_sec, R(idx), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
        grid on;
        xlabel('Lag (s)');
        ylabel('归一化互相关');
        title(sprintf('互相关，峰值时延 = %.4f s', delay_sec));
        legend('互相关', '峰值', 'Location', 'best');
        xlim([delay_sec - half_win, delay_sec + half_win]);
    end
end
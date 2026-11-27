function mae = evaluation_MAE(ref, sig, delay_sec, dt)
%EVALUATION_MAE 时延补偿后的 MAE（截断对齐，不补零）
%
% 输入: ref 激励位置 | sig 实际位置 | delay_sec 时延(s)，正数 = sig 滞后 | dt 步长
% 输出: mae 有效点上的平均绝对误差

    err_thresh = 0.2;    % 只统计 |err| < 该值的点
    show_plot  = 0;      % 1 画图，0 不画

    d = round(delay_sec / dt);        % 时延换算成样本数
    if d < 0, d = -d; [ref, sig] = deal(sig, ref); end
    N = numel(ref);

    % ---- 截断对齐：sig 晚 d 个样本，所以 ref 取前段、sig 取后段 ----
    r = ref(1 : N-d);
    s = sig(1+d : N);

    % ---- 误差与 MAE ----
    err   = abs(r - s);
    valid = err < err_thresh;
    mae   = mean(err(valid));

    % ---- 画图 ----
    if show_plot == 1
        t = (0:numel(err)-1) * dt;
        figure;

        subplot(2,1,1);
        plot(t, rad2deg(r), 'r--', 'LineWidth', 1.2); hold on;
        plot(t, rad2deg(s), 'b-',  'LineWidth', 1.2);
        grid on; ylabel('Position (°)');
        legend('ref（对齐后）', 'sig', 'Location', 'best');
        title(sprintf('补偿 %.3f s 后的波形，MAE = %.4f', delay_sec, mae));

        subplot(2,1,2);
        plot(t, rad2deg(r - s), 'b-', 'LineWidth', 1.0); hold on;
        plot(t(~valid), r(~valid) - s(~valid), 'r.', 'MarkerSize', 8);
        yline( err_thresh, 'k--'); yline(-err_thresh, 'k--');
        grid on; xlabel('Time (s)'); ylabel('ref - sig (°)');
    end
end
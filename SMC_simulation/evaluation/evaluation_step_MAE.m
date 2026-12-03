function [t_mean, mae] = evaluation_step_MAE(ref, sig, dt)
%EVALUATION_STEP_MAE 阶跃信号的收敛时间与收敛后 MAE
%
%   [t_mean, mae] = evaluation_step_MAE(ref, sig, dt)
%
% 输入
%   ref  参考位置（向量）
%   sig  实际位置（与 ref 等长）
%   dt   采样间隔（s）
%
% 输出
%   t_mean  各次阶跃的平均收敛时间（s）；无阶跃时为 0
%   mae     剔除每次阶跃后 t_mean 时长内样本的平均绝对误差
%
% 判断流程
%   1) e = sig - ref，误差正常应接近 0
%   2) |e(k) - e(k-1)| > jump_ratio  →  判定为阶跃
%   3) 从阶跃点向后找：|e| < band 且连续保持 hold_s  →  判定为收敛
%   4) 各次阶跃的收敛时间取平均  →  t_mean
%   5) 剔除每次阶跃后 t_mean 时长内的样本，剩余样本求 MAE

    % ================= 可调参数 =================
    band       = 0.002;     % 收敛带宽（rad）：|e| 小于它算进入目标带
    hold_s     = 0.05;      % 连续进带保持时间（s）：熬过这段才算真收敛
    jump_ratio = 0.08;      % 阶跃阈值，配合方波测试
    % ============================================

    % ---- 输入整理 ----
    ref = ref(:);
    sig = sig(:);

    if numel(ref) ~= numel(sig)
        error('ref 与 sig 长度必须一致（%d vs %d）', numel(ref), numel(sig));
    end
    if ~isscalar(dt) || ~isfinite(dt) || dt <= 0
        error('dt 必须为正的有限标量');
    end

    N = numel(ref);
    e = abs(sig - ref);

    % ================= 1. 误差跳变检测 =================
    de   = abs(diff(e));            % 相邻帧误差变化量
    jump = find(de > jump_ratio) + 1;   % 跳变后的第一个样本

    if isempty(jump)
        fprintf('无阶跃信号\n');
        t_mean = 0;
        mae    = mean(e);
        return;
    end

    % ================= 2. 各次阶跃的收敛时间 =================
    nhold = max(1, round(hold_s / dt));
    Ts    = nan(numel(jump), 1);

    for k = 1:numel(jump)
        j0 = jump(k);

        % 本段的终点：下一次阶跃之前
        if k < numel(jump)
            j1 = jump(k+1) - 1;
        else
            j1 = N;
        end

        if j1 - j0 + 1 < nhold
            continue;               % 段太短，无法判断是否收敛
        end

        inband = e(j0:j1) < band;                       % 进带标记
        ok     = movsum(double(inband), [nhold-1 0]) == nhold;
        idx    = find(ok, 1, 'first');                  % 第一次连续进带

        if ~isempty(idx)
            Ts(k) = (idx - nhold) * dt;   % 从阶跃到连续进带窗口的起点
        end
    end

    % ================= 3. 平均收敛时间 =================
    if all(isnan(Ts))
        % warning('所有阶跃均未在段内收敛，返回 NaN');
        t_mean = NaN;
        mae    = NaN;
        return;
    end

    t_mean = mean(Ts, 'omitnan');

    % ================= 4. 剔除收敛段后计算 MAE =================
    nex  = round(t_mean / dt);
    mask = true(N, 1);

    for k = 1:numel(jump)
        mask(jump(k) : min(N, jump(k)+nex)) = false;
    end

    if ~any(mask)
        warning('剔除收敛段后无剩余样本，MAE 返回 NaN');
        mae = NaN;
    else
        mae = mean(e(mask));
    end
end
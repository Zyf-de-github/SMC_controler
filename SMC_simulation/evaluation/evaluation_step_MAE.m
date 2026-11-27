function [t_mean, mae] = evaluation_step_MAE(ref, sig, dt)
%EVALUATION_STEP_MAE 阶跃信号的收敛时间与剔除瞬态后的 MAE
%
%   [t_mean, mae] = evaluation_step_mae(ref, sig, dt)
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
% 判据
%   阶跃检测：|Δref| > 30% × max|ref|
%   收敛：|sig-ref| < 5% × 该次阶跃幅值，且连续保持 2 ms

    % ---- 可调参数 ----
    band_ratio = 0.05;      % 收敛带宽：5% × 阶跃幅值
    hold_s     = 0.002;     % 连续进带保持时间（s）
    jump_ratio = 0.30;      % 阶跃检测阈值

    % ---- 输入整理 ----
    ref = ref(:);
    sig = sig(:);
    N   = numel(ref);

    if numel(sig) ~= N
        error('ref 与 sig 长度必须一致（%d vs %d）', N, numel(sig));
    end
    if ~isscalar(dt) || ~isfinite(dt) || dt <= 0
        error('dt 必须为正的有限标量');
    end

    A = max(abs(ref));
    if A == 0
        A = 1;
    end
    e = abs(sig - ref);

    % ================= 1. 阶跃检测 =================
    jump = find(abs(diff(ref)) > jump_ratio * A) + 1;   % 跳变后第一个样本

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
        if k < numel(jump)
            j1 = jump(k+1) - 1;     % 本段到下一次阶跃前
        else
            j1 = N;
        end
        if j1 <= j0
            continue;
        end

        amp  = abs(ref(j0) - ref(j0-1));    % 本次阶跃幅值
        band = band_ratio * amp;

        ok  = movsum(double(e(j0:j1) < band), [nhold-1 0]) == nhold;
        idx = find(ok, 1, 'first');
        if ~isempty(idx)
            Ts(k) = (idx - 1) * dt;         % 从跳变到进带
        end
    end

    if all(isnan(Ts))
        warning('所有阶跃均未收敛，无法统计收敛时间');
        t_mean = NaN;
    else
        t_mean = mean(Ts, 'omitnan');
    end

    % ================= 3. 剔除瞬态后的 MAE =================
    if isnan(t_mean)
        mae = NaN;
        return;
    end

    nex  = round(t_mean / dt);
    mask = true(N, 1);
    for k = 1:numel(jump)
        mask(jump(k) : min(N, jump(k) + nex)) = false;
    end

    if ~any(mask)
        warning('剔除阶跃瞬态后无剩余样本，MAE 返回 NaN');
        mae = NaN;
    else
        mae = mean(e(mask));
    end
end
clear; clc; close all;


main();

% 基础滑模控制 (SMC) 仿真
function main()
    %% 参数设置
    T = 3;             % 仿真总时长 (秒)
    dt = 0.001;         % 仿真步长 (秒)
    
    
    switch_track = 4;   % 0:关激励信号
                        % 1:正弦连续信号
                        % 2:正弦阶跃信号
                        % 3:变频变幅阶跃信号
                        % 4:方波阶跃测试信号
    
    switch_filter = 0;  % 0:滤波器关
                        % 1:滤波器开
    
    switch_force = 0;   % 0:外部扰动力关
                        % 1:外部扰动力开

    switch_compare = 0; % 0:关闭PID对比
                        % 1:开启PID对比
    
    switch_debuge = 0;  % 0:定性分析跟踪效果
                        % 1:定量对比各个sigma逼近、向函数运动等内容
    

    %% ===== 电机与负载（真实参数）=====
    T_peak  = 7.0;                 % N·m 峰值转矩
    n_max   = 200;                 % rpm 空载转速
    w_max   = n_max*2*pi/60;       % 20.944 rad/s

    J0      = 0.02;                 % kg·m² 标称惯量（控制器用）
    J_real  = 0.02;                 % kg·m² 真实惯量（失配测试改成 0.28）
    T_c     = 0;%.1;                 % N·m 库仑摩擦
    b_visc  = 0;%.005;                % N·m·s/rad 粘滞
    d_amp   = 1.5;                 % N·m 扰动峰值

    % 以下为控制器内部使用的"加速度量"（rad/s²），全部由上面推导
    a_max  = (T_peak - T_c)/J0;    % 345.0
    d_acc  = d_amp/J0;             % 75   ← L 必须大于它


    % PID对比参数
    Kp_PID    = 4000;
    Ki_PID    = 20;
    Kd_PID    = 150;
    z_PID     = 0;      % 积分器状态
    z_PID_max = 2.0;    % 积分限幅（抗饱和）

    % 滤波器参数
    wn = 50;           % 自然频率
    zeta = 0.85;          % 阻尼比
    

    % HONFITSMC
    % 1、
    u0_HON=200;% >0 收敛时间与u0呈反比
    b0_HON=9;% >0 收敛时间与b0呈正比

    % 2、
    L_HON=d_acc+10;
    n_HON=0.3; % 正参数
    lambda1_HON=0.5;% 正参数
    lambda2_HON=0.1;% 正参数
    c_HON=10; %类似于PID的D

    % 3、
    width=0.02;         % 边界层厚度；须满足 width > (n+L)*dt/2，否则线性区增益超 2/dt 会抖振
    b_HON=1;
    e_HON=0.8; % 0<e<1;
    c0_HON=0.8; % 0<c0<1
    v_env = w_max; %由最大空载转速计算的力矩上限
    func_HON_temp=0; % 中间变量


    %% 各类初始化及调试参数设置
    % 状态初始化
    x1 = 1;             % 初始位置 x1(0) = 1
    x2 = 0;             % 初始速度 x2(0) = 0
    x3 = 0;
    exp_acc_ave=0;
    exp_spd_ave=0;
    exp_pos_ave=0;
    u = 0;              % 初始控制输入
    exp_pos_last = 0;   % 前一帧位置变量
    sigma=0;

    x1_compare=x1;
    x2_compare=x2;
    x3_compare=x3;
    exp_pos_last_compare=0;
    err_pos_compare=0;
    err_spd_compare=0;
    exp_acc_ave_compare=0;
    exp_spd_ave_compare=0;
    exp_pos_ave_compare=0;
    u_compare=0;

    err_pos=0;
    err_spd=0;
    err_acc=0;
    err_acc_compare=0;
    exp_pos=0;
    f_dist=0;

    % 用于记录数据的数组
    history_x1 = zeros(1, T/dt);    % 位置
    history_x1_compare = zeros(1, T/dt);
    history_x_ave = zeros(1, T/dt);
    history_x2 = zeros(1, T/dt);    % 速度
    history_esp = zeros(1, T/dt);   % 预期位置
    history_sigma = zeros(1, T/dt); % sigma
    history_u  = zeros(1, T/dt);    % 控制器输出（加速度 rad/s²）
    history_f  = zeros(1, T/dt);    % 阻力
    history_t  = 0:dt:T-dt;         % 时间t
    history_tau = zeros(1, T/dt);   % 实际施加的力矩 N·m
    history_u_compare      = zeros(1, T/dt);
    history_ulim           = zeros(1, T/dt);
    history_ulim_compare   = zeros(1, T/dt);
    

    %% 主循环数据处理代码
    for k = 1:length(history_t)
        t = history_t(k);
        func_track();
        func_fliter();
        func_force();

        %% PID对比
        if(switch_compare==1)
            controler_PID()
        end
        % HONFITSMC 高阶非奇异快速积分终端滑模
        controler_HON();
    
        %% --- D. 记录数据 ---
        % ---- 控制律输出的是"加速度"，换算成力矩 ----
        a_cmd = u;                                              % rad/s²，控制器输出
        [tau_cmd, u_lim_k] = torque_envelope(J0*a_cmd, x2);     % 加速度 → 力矩（非对称包络）
        history_ulim(k) = u_lim_k;

        if switch_compare == 1
            [u_compare, u_lim_c] = torque_envelope(u_compare, x2_compare);
            history_ulim_compare(k) = u_lim_c;
        end
        history_u_compare(k) = u_compare;

        % ---- 记录 ----
        history_x1(k) = x1;
        history_x1_compare(k) = x1_compare;
        history_x_ave(k) = exp_pos_ave;
        history_x2(k) = x2;
        history_esp(k) = exp_pos;
        history_sigma(k) = sigma;
        history_f(k) = f_dist;
        history_u(k) = u;
        history_tau(k)  = tau_cmd;  

        % ---- 同一个物理植物（两边完全一致）----
        x1_dot = x2;
        x2_dot = (tau_cmd - b_visc*x2 - T_c*sign(x2) + f_dist) / J_real;
        x1_dot_compare = x2_compare;
        x2_dot_compare = (u_compare - b_visc*x2_compare - T_c*sign(x2_compare) + f_dist) / J_real;

        x1 = x1 + x1_dot*dt;
        x2 = x2 + x2_dot*dt;
        x3 = x2_dot;
        x1_compare = x1_compare + x1_dot_compare*dt;
        x2_compare = x2_compare + x2_dot_compare*dt;
        x3_compare = x2_dot_compare;
    
    end

    overshoot = max(0, -min(history_x1));          % 全程最大负向偏移
    fprintf('  超调 %.2f%% (%.4f rad)\n', 100*overshoot/abs(history_x1(1)), overshoot);
    fprintf('  实际参数: u0=%.1f b0=%.1f c=%.1f L=%.1f n=%.1f width=%.3f\n', ...
        u0_HON, b0_HON, c_HON, L_HON, n_HON, width);
    fprintf('  饱和占比 %.1f%% | 峰值力矩 %.2f N·m | 末段 std(τ) %.4f N·m | 峰值转速 %.2f rad/s (%.0f rpm)\n', ...
        100*mean(abs(history_tau) >= 0.995*history_ulim), max(abs(history_tau)), ...
        std(history_tau(end-1000:end)), max(abs(history_x2)), max(abs(history_x2))*60/(2*pi));

    % ===== 控制器对比 =====

    mH = metrics(history_x1);
    satH = 100*mean(abs(history_tau) >= 0.995*history_ulim);
    fprintf('\n===== 阶跃响应对比 =====\n');
    fprintf('  HON : 捕获 %s | 超调 %5.2f%% | RMSE %.4f | 饱和 %5.1f%% | 峰值 %.2f N·m\n', ...
        fmtc(mH.t_catch), mH.overshoot, mH.rmse, satH, max(abs(history_tau)));
    if switch_compare == 1
        mP = metrics(history_x1_compare);
        satP = 100*mean(abs(history_u_compare) >= 0.995*history_ulim_compare);
        fprintf('  PID : 捕获 %s | 超调 %5.2f%% | RMSE %.4f | 饱和 %5.1f%% | 峰值 %.2f N·m\n', ...
            fmtc(mP.t_catch), mP.overshoot, mP.rmse, satP, max(abs(history_u_compare)));
    end

    fprintf('  x1(0)=%.4f | band=%.4f | J_real=%.3f | T_peak=%.2f | max|tau|=%.3f N·m\n', ...
    history_x1(1), mH.band, J_real, T_peak, max(abs(history_tau)));
    fprintf('  理想下限 = %.4f s（忽略转速包络，实际不可达，仅作参考）\n', ...
    2*sqrt((abs(history_x1(1))-mH.band)/(T_peak/J_real)));

    if switch_track == 4 && isfield(mH,'t_all')
        fprintf('  逐段调节时间 (s): '); fprintf('%.3f ', mH.t_all); fprintf('\n');
    end


    % 期望位置和实际位置对比
    draw_cur_target();

    % 相关性分析和时延补偿后的位置误差分析
    draw_dependency_error();
    
    if(switch_debuge==1)
        % 速度位置收敛曲线
        draw_spd_pos_toeque();

        % 外部扰动力与抗扰动输出力矩对比
        draw_sigma_track();
    end
    

    %% 控制器函数

    % PID 对比
    function controler_PID()
        e_p = err_pos_compare;
        e_d = err_spd_compare;
        z_PID = bound(z_PID + e_p*dt, z_PID_max);          % 抗积分饱和
        u_compare = -(Kp_PID*e_p + Ki_PID*z_PID + Kd_PID*e_d) + exp_acc_ave_compare;
    end

    % HONFITSMC 高阶非奇异快速积分终端滑模
    function controler_HON()
        s0_HON = err_pos;
        func_HON_data = func_HON(s0_HON, err_spd, u0_HON, b0_HON, c0_HON);
        func_HON_temp = bound(func_HON_temp + func_HON_data*dt, v_env);
        s1_HON = err_spd + c_HON*s0_HON + func_HON_temp;
        sigma  = s1_HON;

        % s1_dot = u - a_ref + c*e_dot + z_dot
        % 要令 s1_dot = -到达律，必须同时抵消 +c*e_dot 和 +z_dot
        a_HON = exp_acc_ave ...
              - c_HON * err_spd ...
              - func_HON_data ...
              - (n_HON + L_HON) * sat(s1_HON, width) ...
              - lambda1_HON * power(abs(s1_HON), e_HON) * sign(s1_HON) ...
              - lambda2_HON * s1_HON;

        u = a_HON / b_HON;      % b_HON 是控制增益，必须整体除，不能只除前馈项
    end


    %% 调试函数
    % 期望位置和实际位置对比
    function draw_cur_target()
        figure('Name', '控制效果图', 'Position', [100 100 800 600]); hold on;
        plot(history_t, history_esp,   'r-', 'LineWidth', 2, 'DisplayName', '目标位置 x_{exp}');
        if switch_filter == 1
            plot(history_t, history_x_ave, 'b--', 'LineWidth', 1.5, 'DisplayName', '滤波后预期位置 x_{ave}');
        end
        plot(history_t, history_x1,    'g-', 'LineWidth', 2, 'DisplayName', '当前位置 x');
        if switch_compare == 1
            plot(history_t, history_x1_compare, 'Color', [0.5 0.5 0.5], 'LineWidth', 2, 'DisplayName', 'PID对比位置 x_{cmp}');
        end
        yline(0, 'k-', 'LineWidth', 1, 'HandleVisibility', 'off');
        legend('Location', 'best');
        title('速度位置收敛曲线');
        xlabel('时间 (s)');
        ylabel('状态量');
        grid on;
        hold off;
    end

    % 相关性分析和时延补偿后的位置误差分析
    function draw_dependency_error()
        % ===== 调试参数 =====
        change_rate = 10;       % 误差变化率阈值 (1/s)，超过视为剧烈瞬态
        band_ratio  = 0.01;     % 相对带宽：1% × 参考峰值幅值
        hold_time   = 0.1;      % 连续进带保持时间 (s)
        jump_ratio  = 0.2;      % 参考跳变判定：|Δref| > 20% 峰值

        % ===== 基本量 =====
        A_ref = max(abs(history_esp));
        if A_ref <= 0, A_ref = 1; end
        band  = band_ratio * A_ref;
        nhold = max(1, round(hold_time / dt));

        figure('Name', '误差分析指标', 'Position', [150 150 820 650]);

        % ---------- 图1：互相关 ----------
        subplot(2,1,1);
        x1_detrend  = history_x1  - mean(history_x1);
        esp_detrend = history_esp - mean(history_esp);
        maxlag = round(1.0 / dt);

        if std(history_esp) < 1e-9          % 参考是常数 → 互相关无意义
            delay_samples = 0;  delay_time = NaN;
            text(0, 0, '无激励，时延不可测', 'HorizontalAlignment', 'center');
            xlim([-1 1]); ylim([-0.1 0.1]);
        else
            [c_depend, lags] = xcorr(esp_detrend, x1_detrend, maxlag, 'coeff');
            [~, max_idx]  = max(c_depend);
            delay_raw     = lags(max_idx) * dt;
            delay_samples = lags(max_idx);
            if abs(delay_samples) >= maxlag      % 峰落在边界 = 无效
                delay_samples = 0;  delay_time = NaN;
            else
                delay_time = delay_raw;
            end
            plot(lags * dt, c_depend, 'r-', 'LineWidth', 2); hold on;
            plot(delay_raw, c_depend(max_idx), 'ko', ...
                 'MarkerFaceColor', [1 1 1], 'MarkerSize', 8);
        end

        if isnan(delay_time), str_delay = '不可测';
        else,                 str_delay = sprintf('%+.3f s', delay_time); end

        title(sprintf('最大互相关 (\\Delta t = %s)', str_delay), ...
            'Units','normalized','Position',[0.02 0.95 0], ...
            'HorizontalAlignment','left','VerticalAlignment','top');
        xlabel('时延 (s)');
        ylabel('相关系数');
        grid on;

        % ---------- 时延对齐（不改写 history_esp）----------
        nOv = delay_samples;

        if nOv >= 0
            idx_esp = (1 + nOv) : numel(history_esp);
            idx_x1  = 1 : (numel(history_esp) - nOv);
        else
            idx_esp = 1 : (numel(history_esp) + nOv);
            idx_x1  = (1 - nOv) : numel(history_x1);
        end
        nLen    = min(numel(idx_esp), numel(idx_x1));
        idx_esp = idx_esp(1:nLen);
        idx_x1  = idx_x1(1:nLen);

        t_aligned   = reshape(history_t(idx_esp), [], 1);
        err_aligned = reshape(history_esp(idx_esp) - history_x1(idx_x1), [], 1);
        esp_aligned = reshape(history_esp(idx_esp), [], 1);

        err_rate = abs(gradient(err_aligned, dt));
        err_abs  = abs(err_aligned);

        % ---------- 指标1：捕获时间（后向窗口，因果判定）----------
        ok_catch = movsum(double(err_abs < band), [nhold-1, 0]) == nhold;
        jCatch   = find(ok_catch, 1, 'first');
        mask_trans = false(size(err_abs));
        if isempty(jCatch)
            t_catch = NaN;
        else
            idx_catch = jCatch - nhold + 1;          % 真正进带的第一点
            t_catch   = t_aligned(idx_catch);
            mask_trans(1:idx_catch) = true;          % 捕获前视为未收敛
        end

        % ---------- 掩膜 & 有效 RMSE ----------
        mask_drop = (err_rate > change_rate) | mask_trans;
        valid_idx = ~mask_drop;
        if any(valid_idx)
            rmse_valid = sqrt(mean(err_aligned(valid_idx).^2));
        else
            rmse_valid = NaN;
        end

        % ---------- 指标2：阶跃逼近时延（仅参考真跳变时统计）----------
        step_starts = find(abs(diff(esp_aligned)) > jump_ratio * A_ref) + 1;
        nhold_s = max(1, round(0.01 / dt));
        settle  = nan(numel(step_starts), 1);
        for ii = 1:numel(step_starts)
            i0 = step_starts(ii);
            if ii < numel(step_starts)
                i1 = step_starts(ii+1) - 1;
            else
                i1 = numel(err_abs);
            end
            if i1 <= i0, continue; end
            seg_in = (err_abs(i0:i1) <= band) & (err_rate(i0:i1) < change_rate);
            ok_s   = movsum(double(seg_in), [nhold_s-1, 0]) == nhold_s;
            jj     = find(ok_s, 1, 'first');
            if ~isempty(jj)
                settle(ii) = t_aligned(i0 + jj - nhold_s) - t_aligned(i0);
            end
        end
        if isempty(settle) || all(isnan(settle))
            mean_settle = NaN;
        else
            mean_settle = mean(settle, 'omitnan');
        end

        % ---------- 文字化 ----------
        if isnan(t_catch),     str_catch  = '未进带'; else, str_catch  = sprintf('%.3f s', t_catch);     end
        if isnan(mean_settle), str_settle = '无阶跃'; else, str_settle = sprintf('%.3f s', mean_settle); end

        fprintf(['>>> 捕获 %s | 有效RMSE %.4f | 时延 %s | 阶跃逼近 %s' ...
                 ' | band %.3f, hold %.2f s\n'], ...
                 str_catch, rmse_valid, str_delay, str_settle, band, hold_time);
        if any(~isnan(settle))
            fprintf('    阶跃明细: '); fprintf('%.3f ', settle); fprintf('\n');
        end

        % ---------- 图2：误差分析 ----------
        subplot(2,1,2); hold on; grid on;
        ymax = 1.15 * max(abs(err_aligned));
        if ~isfinite(ymax) || ymax <= 0, ymax = 1; end

        y_patch = double(mask_drop) * ymax;
        area(t_aligned,  y_patch, 'FaceColor', [0.3 0.3 0.3], 'EdgeColor', 'none', ...
            'DisplayName', '已剔除段 (捕获前 + 剧烈瞬态)');
        area(t_aligned, -y_patch, 'FaceColor', [0.3 0.3 0.3], 'EdgeColor', 'none', ...
            'HandleVisibility', 'off');

        plot(t_aligned, err_aligned, 'Color', [1 0.5 0.5], 'LineWidth', 1, ...
            'DisplayName', '原始误差 (去时延)');
        plot(t_aligned(valid_idx), err_aligned(valid_idx), 'g-', 'LineWidth', 1.5, ...
            'DisplayName', '有效跟踪误差');

        yline(band,  'r--', 'LineWidth', 1.2, ...
            'DisplayName', sprintf('±%.0f%% 带 (%.3f)', band_ratio*100, band));
        yline(-band, 'r--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
        yline(0, 'k-', 'LineWidth', 0.5, 'HandleVisibility', 'off');
        if ~isnan(t_catch)
            plot([t_catch t_catch], [-ymax ymax], 'c--', 'LineWidth', 1.5, ...
                'DisplayName', sprintf('捕获时刻 %.2f s', t_catch));
        end

        ylim([-ymax, ymax]);
        xlabel('时间 (s)'); ylabel('误差');
        title(sprintf('捕获 %s | 有效RMSE %.4f | 时延 %s | 阶跃逼近 %s', ...
              str_catch, rmse_valid, str_delay, str_settle), 'FontSize', 10);
        legend('Location', 'southeast');
    end
    
    % 调试速度位置收敛曲线 及 控制力矩
    function draw_spd_pos_toeque()
        figure('Name', 'SMC 仿真结果', 'Position', [100 100 800 600]);
        % 图1：位置和速度收敛曲线
        subplot(2,1,1);
        plot(history_t, history_x1, 'r-', 'LineWidth', 2); hold on;
        plot(history_t, history_x2, 'g-', 'LineWidth', 2);
        yline(0, 'k-', 'LineWidth', 1);
        title('速度位置收敛曲线');
        xlabel('时间 (s)');
        ylabel('状态量');
        legend('位置 x_1', '速度 x_2', 'Location', 'best');
        grid on;
        % 图2：外部扰动力与抗扰动输出力矩
        subplot(2,1,2);
        plot(history_t, history_tau, 'r-', 'LineWidth', 2);hold on;
        plot(history_t, -history_f, 'g-', 'LineWidth', 2);
        title('控制力矩 τ(t)');
        xlabel('时间 (s)');
        ylabel('力矩 (N·m)');
        legend('驱动力矩 τ', '扰动力 f', 'Location', 'best');
        grid on;
    end
    
    % 调试sigma收敛 及 相轨迹函数
    function draw_sigma_track()
        %% sigma收敛曲线 及 滑模面逼近轨迹
        figure('Name', 'SMC 滑模面运动状态', 'Position', [100 100 800 600]);
        % 图1：滑模面收敛曲线
        subplot(2,1,1);
        plot(history_t, history_sigma, 'b-', 'LineWidth', 1.5);
        title('sigma 收敛曲线');
        xlabel('时间 (s)');
        ylabel('sigma');
        grid on;
        
        % 图2：相轨迹
        subplot(2,1,2);
        % 理想轨迹
        x1_line = linspace(min(min(history_x1),-0.5), max(max(history_x1),0.5), 100); 
        x2_line_SMC = -c_HON * x1_line; 
        x2_line_TSMC = -c_HON * sqrt(abs(x1_line)) .* sign(x1_line);
        plot(x1_line, x2_line_SMC, 'r--', 'LineWidth', 1.5); hold on;
        plot(x1_line, x2_line_TSMC, 'b--', 'LineWidth', 1.5); hold on;
        % 实际轨迹
        plot(history_x1, history_x2, 'k-', 'LineWidth', 1.5);
        title('相轨迹');
        xlabel('x1 (位置)');
        ylabel('x2 (速度)');
        legend('理想滑模面 (x_2 = -c x_1)', ...
            '理想滑模面 (x_2 = -c x_1^{0.5} sign(x_1))', ...
            '实际相轨迹', 'Location', 'best');
        grid on;
    end



    %% 功能函数
    % 滤波函数
    function func_fliter()
        if(switch_filter==0)
            % 原始估计器：差分求导，但阶跃跳变处不构造虚假速度
            dref = exp_pos - exp_pos_last;
            if abs(dref) > 200*dt           % 等效速度 > 200 rad/s → 判为阶跃
                exp_spd = 0;
            else
                exp_spd = dref/dt;
            end
            exp_spd = bound(exp_spd, 50);

            err_pos     = x1 - exp_pos;
            err_spd     = x2 - exp_spd;
            exp_pos_ave = exp_pos;          % 关滤波时："滤波后参考" = 参考本身
            exp_spd_ave = exp_spd;
            exp_acc_ave = 0;
            exp_pos_last = exp_pos;

            dref_c = exp_pos - exp_pos_last_compare;
            if abs(dref_c) > 200*dt
                exp_spd_compare = 0;
            else
                exp_spd_compare = dref_c/dt;
            end
            exp_spd_compare = bound(exp_spd_compare, 50);

            err_pos_compare     = x1_compare - exp_pos;
            err_spd_compare     = x2_compare - exp_spd_compare;
            exp_acc_ave_compare = 0;
            exp_pos_last_compare = exp_pos;
        else
            % 二阶参考滤波器
            exp_acc_ave = wn*wn*(exp_pos - exp_pos_ave) - 2*zeta*wn*exp_spd_ave;
            exp_spd_ave = exp_spd_ave + exp_acc_ave*dt;
            exp_pos_ave = exp_pos_ave + exp_spd_ave*dt;
            err_pos = x1 - exp_pos_ave;
            err_spd = x2 - exp_spd_ave;
            err_acc = x3 - exp_acc_ave;

            exp_acc_ave_compare = wn*wn*(exp_pos - exp_pos_ave_compare) - 2*zeta*wn*exp_spd_ave_compare;
            exp_spd_ave_compare = exp_spd_ave_compare + exp_acc_ave_compare*dt;
            exp_pos_ave_compare = exp_pos_ave_compare + exp_spd_ave_compare*dt;
            err_pos_compare = x1_compare - exp_pos_ave_compare;
            err_spd_compare = x2_compare - exp_spd_ave_compare;
            err_acc_compare = x3_compare - exp_acc_ave_compare;
        end
    end

    % 扰动函数
    function func_force()
        % 外部扰动（N·m），峰值 1.5 = 21% 峰值转矩
        if switch_force == 0
            f_dist = 0;
        else
            seg = [-0.25, 0.50, -0.75, 1.00, -1.25];
            idx = min(5, floor(t/(T/5)) + 1);
            f_dist = seg(idx) + 0.25*sin(20*t);
        end
    end

    % 跟踪函数
    function func_track()
        if(switch_track==1)
            % 正弦跟踪
            exp_pos = sin(t) + sin(t*2) + sin(t*3);
        elseif(switch_track==2)
            % 正弦阶跃
            period = 1;
            range = 1;
            t_mod = mod(t + period/2, period) - period/2;   % [-period/2, period/2)
            exp_pos = range * sin(pi * t_mod / period);         % 缩放：端点对应 ±π/2
        elseif(switch_track==3)
            % 变频幅度阶跃
            if(t<=T/5)
                period = 1/3;
                range = 1;
            elseif(T/5<t&&t<=2*T/5)
                period = 2/3;
                range = 2;
            elseif(2*T/5<t&&t<=3*T/5)
                period = 1/3;
                range = 1;
            elseif(3*T/5<t&&t<=4*T/5)
                period = 2/3;
                range = 2;
            else
                period = 1/3;
                range = 1;
            end
            t_mod = mod(t + period/2, period) - period/2;   % [-period/2, period/2)
            exp_pos = range * sin(pi * t_mod / period);         % 缩放：端点对应 ±π/2
        elseif(switch_track==4)
            % 阶跃序列（专用于收敛时间统计）
            step_times = [T/8, 2*T/8, 3*T/8, 4*T/8, 5*T/8, 6*T/8, 7*T/8];
            step_vals  = [1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0];   % 每段幅值 1
            exp_pos = 0;
            for i = 1:numel(step_times)
                if t >= step_times(i)
                    exp_pos = step_vals(i); 
                end
            end
        else
            exp_pos = 0;
        end
    end

    % 饱和函数（边界层）
    function data = sat(x,width)
        if(width==0)
           error("除数为0");
        end
    
        if(x>=width)
           data=1;
        elseif(x<=-width)
            data=-1;
        else 
            data=x/width;
        end
    end
    
    % 截断函数
    function data = bound(x,value)
        if(x>value)
            data=value;
        elseif(x<-value)
            data=-value;
        else
            data=x;
        end
    end

    % 电机力矩包络（非对称）：电动方向受反电动势限制，制动方向全转矩可用
    function [tau_out, tau_lim] = torque_envelope(tau_des, vel)
        tau_mot = T_peak * max(0, 1 - abs(vel)/w_max);   % 电动方向可用力矩
        if vel >= 0
            lo = -T_peak;    hi = tau_mot;               % 正转：反向一侧是制动
        else
            lo = -tau_mot;   hi = T_peak;                % 反转：正向一侧是制动
        end
        tau_out = min(max(tau_des, lo), hi);
        if tau_des >= 0
            tau_lim = hi;
        else
            tau_lim = -lo;
        end
    end
    
    % HON控制器中间计算函数
    function data = func_HON(value,value_dot,u0,b0,c0)
        r0=c0/(2-c0);
        func1 = u0 * sign(value) * ...
                power(abs(log(value + power(1 + value * value, 0.5))), r0) * ...
                power(1 + value * value, 0.5);
        func2 = b0 * power(abs(value_dot), c0) * sign(value_dot) * ...
                power(1 + value * value, (1 - c0) / 2);
        func3 = -value * value_dot * value_dot * power(1 + value * value, -1);
        data = func1 + func2 + func3;
    end

    % 统一指标计算（输入位置序列，输出 struct）
    function m = metrics(xs)
        e = history_esp(:) - xs(:);
        t = history_t(:);
        A_ref = max(abs(history_esp));
        if A_ref <= 0, A_ref = 1; end
        m.band = 0.05 * A_ref;
        nhold  = max(1, round(0.10 / dt));

        ok = movsum(double(abs(e) < m.band), [nhold-1, 0]) == nhold;
        j  = find(ok, 1, 'first');
        if isempty(j)
            m.t_catch = NaN;   seg = e;
        else
            m.t_catch = t(j - nhold + 1);
            seg = e(t >= m.t_catch);
        end
        m.rmse = sqrt(mean(seg.^2));

        if std(history_esp) < 1e-9        % 恒定参考时才有超调的定义
            m.overshoot = 100 * max(0, -min(xs)) / abs(xs(1));
        else
            m.overshoot = NaN;
        end
    end

    function s = fmtc(v)
        if isnan(v), s = '  未进带 '; else, s = sprintf('%6.3f s', v); end
    end

    % 多阶跃指标（每段独立算调节时间与超调）
    function m = metrics_step(xs)
        e = history_esp(:) - xs(:);
        t = history_t(:);
        A_ref = max(abs(history_esp));  if A_ref <= 0, A_ref = 1; end
        band  = 0.05 * A_ref;
        nhold = max(1, round(0.10 / dt));

        % 检出参考跳变（含 t=0 的起点）
        dref = abs(diff([history_esp(1), history_esp(:)]));
        jump = find(dref > 0.3 * A_ref);
        seg0 = [1; jump(:)];
        nseg = numel(seg0);
        seg_val = history_esp(seg0);

        Ts = nan(nseg,1);  OS = nan(nseg,1);

        for ii = 1:nseg
            i0 = seg0(ii);
            if ii < nseg, i1 = seg0(ii+1) - 1; else, i1 = numel(e); end
            if i1 <= i0, continue; end

            % 调节时间：段内第一次连续进带
            ok = movsum(double(abs(e(i0:i1)) < band), [nhold-1, 0]) == nhold;
            j  = find(ok, 1, 'first');
            if ~isempty(j)
                Ts(ii) = t(i0 + j - nhold) - t(i0);
            end

            % 超调：沿本段运动方向越过目标的深度
            if ii == 1, prev = xs(1); else, prev = seg_val(ii-1); end
            dv  = seg_val(ii) - prev;
            seg = xs(i0:i1);
            if dv >= 0
                OS(ii) = 100*max(0, max(seg) - seg_val(ii)) / max(abs(dv), eps);
            else
                OS(ii) = 100*max(0, seg_val(ii) - min(seg)) / max(abs(dv), eps);
            end
        end

        m.t_all = Ts;                                   % 每段的调节时间
        if any(~isnan(Ts)), m.t_catch = mean(Ts(~isnan(Ts))); else, m.t_catch = NaN; end
        if any(~isnan(OS)), m.overshoot = max(OS(~isnan(OS))); else, m.overshoot = NaN; end
        m.band  = band;

        % RMSE：只统计各段进带之后
        mask = true(size(e));
        for ii = 1:nseg
            if ~isnan(Ts(ii))
                i0 = seg0(ii);
                mask(i0 : min(numel(e), i0 + round(Ts(ii)/dt) - 1)) = false;
            end
        end
        m.rmse = sqrt(mean(e(mask).^2));
    end




end
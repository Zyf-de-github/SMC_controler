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
    
    switch_debuge = 1;  % 0:定性分析跟踪效果
                        % 1:定量对比各个sigma逼近、向函数运动等内容
    
    % 基本参数
    c=6;               % 滑模面参数 (决定了滑模运动时的收敛速度)，对应现实的转动惯量                 
    L=9;               % 切换增益 (必须大于扰动的最大上界 L)     
    alpha=4;            % 人为设计的收敛速度         
    width=0.02;         % 边界层厚度 (用于平滑 sign 函数，防止仿真发散)
    
    % 滤波器参数
    wn = 50;           % 自然频率
    zeta = 0.85;          % 阻尼比
    
    %% ===== 电机与负载（真实参数）=====
    T_peak  = 7.0;                 % N·m 峰值转矩
    n_max   = 200;                 % rpm 空载转速
    w_max   = n_max*2*pi/60;       % 20.944 rad/s

    J0      = 0.02;                 % kg·m² 标称惯量（控制器用）
    J_real  = 0.02;                 % kg·m² 真实惯量（失配测试改成 0.28）
    T_c     = 0.1;                 % N·m 库仑摩擦
    b_visc  = 0.005;                % N·m·s/rad 粘滞
    d_amp   = 1.5;                 % N·m 扰动峰值

    % 以下为控制器内部使用的"加速度量"（rad/s²），全部由上面推导
    a_max  = (T_peak - T_c)/J0;    % 33.0
    d_acc  = d_amp/J0;             % 7.5   ← L 必须大于它

    %% PID对比参数
    Kp_PID    = 4000;
    Ki_PID    = 20;
    Kd_PID    = 150;
    z_PID     = 0;      % 积分器状态
    z_PID_max = 2.0;    % 积分限幅（抗饱和）


    %% 各类SCM控制器参数
    % SMC基本参数
    c_SMC = c;                              % 滑模面参数 (决定了滑模运动时的收敛速度)，对应现实的转动惯量
    L_SMC = L;                              % 切换增益 (必须大于扰动的最大上界 L)
    alpha_SMC = alpha;                      % 人为设计的收敛速度
    rho_SMC = L_SMC + alpha_SMC/sqrt(2);    % 综合切换增益
    
    % QSMC参数
    c_QSMC = c;                                 % 滑模面参数 (决定了滑模运动时的收敛速度)，对应现实的转动惯量
    L_QSMC = L;                                 % 切换增益 (必须大于扰动的最大上界 L)
    alpha_QSMC = alpha;                         % 人为设计的收敛速度
    rho_QSMC = L_QSMC + alpha_QSMC/sqrt(2);     % 综合切换增益
    width_QSMC = width;                         % 边界层厚度 (用于平滑 sign 函数，防止仿真发散)
    
    % ASMC参数
    c_ASMC = c;             % 滑模面参数 (决定了滑模运动时的收敛速度)，对应现实的转动惯量
    c_bar_ASMC=5;           % 物理阻尼
    L_ASMC=L;               % 切换增益 (必须大于扰动的最大上界 L)
    L_bar_ASMC=1;           % 二阶切换增益 (必须大于扰动切换变换速率的上界L_bar)
    alpha_ASMC = alpha;     % 人为设计的收敛速度
    width_ASMC= width;      % 边界层厚度 (用于平滑 sign 函数，防止仿真发散)
    
    v_ASMC = 0;             % u的导数中间变量
    last_sigma_ASMC = 0;    % 离散差分中间变量
    
    % TSMC参数
    rho_TSMC = 100;         %rho充分大且能收敛
    c_TSMC = c;
    width_TSMC = width;
    L_TSMC = L;
    p_TSMC = 5;    % p%2==1 && 1>q/p
    q_TSMC = 3;    % q%2==1 && 1>q/p
    B_TSMC = 1;
    
    % NTSMC参数
    c_NTSMC = c;
    width_NTSMC = width;
    L_NTSMC = L;
    p_NTSMC = 5;    % p%2==1 && 1<p/q<2
    q_NTSMC = 3;    % q%2==1 && 1<p/q<2
    B_NTSMC = 1;
    
    % Full-TSMC参数
    a_Full = 0.85;  % 0<a<1
    c1_Full = 15;
    c2_Full = 5;
    Fx = 5;  % 外界扰动的上界
    Dx = 10;  % 外界扰动变化率的上界
    B_Full = 1;
    err_spd_last_Full = 0; % 中间变量
    u_n_temp = 0; % 中间变量
    
    % ISMC参数
    c_ISMC = c;                                 % 滑模面参数 (决定了滑模运动时的收敛速度)，对应现实的转动惯量
    L_ISMC = L;                                 % 切换增益 (必须大于扰动的最大上界 L)
    alpha_ISMC = alpha;                         % 人为设计的收敛速度
    rho_ISMC = L_ISMC + alpha_ISMC/sqrt(2);     % 综合切换增益
    width_ISMC= width;                          % 边界层厚度 (用于平滑 sign 函数，防止仿真发散)
    c2_ISMC=80;
    u1_ISMC=0;                                  % u1中间变量，用于补偿状态不在滑模面的力矩
    u2_ISMC=0;                                  % u2中间变量，用于让滑模面趋近于0的力矩
    z_ISMC=0;                                   % u2的积分中间量
    






    % HONFITSMC
    % b_HON=1;
    % L_HON=L;
    % n_HON=4; % 正参数
    % c_HON=6;
    % lambda1_HON=6;% 正参数
    % lambda2_HON=2;% 正参数
    % e_HON=0.8; % 0<e<1;
    % u0_HON=16;% >0 正比于c_HON
    % b0_HON=2;% >0
    % c0_HON=0.8; % 0<c0<1
    % func_HON_temp=0; % 中间变量
    % err_spd_last_HON=0; % 中间变量

    % 1、
    u0_HON=200;% >0 收敛时间与u0呈反比
    b0_HON=9;% >0 收敛时间与b0呈正比

    % 2、
    L_HON=100;
    n_HON=0.3; % 正参数
    lambda1_HON=0.5;% 正参数
    lambda2_HON=0.1;% 正参数
    c_HON=10; %类似于PID的D

    b_HON=1;
    e_HON=0.8; % 0<e<1;
    c0_HON=0.8; % 0<c0<1
    v_env = w_max; %由最大空载转速计算的力矩上限
    func_HON_temp=0; % 中间变量
    err_spd_last_HON=0; % 中间变量
    





    % STASMC参数
    C_STA = 60;                 % 总扰动的上界
    width_STA = width;          % 边界层厚度 (用于平滑 sign 函数，防止仿真发散)
    c_STA = 1.5 * sqrt(C_STA);  % 中间变量
    b_SAT = 1.1 * C_STA;        % 中间变量
    w_STA = 0;                  % 中间变量
    
    % FTSMC参数
    c_FTSMC = c;
    width_FTSMC = width;
    c2_FTSMC = 2;
    b_FTSMC = 2;
    q_FTSMC = 1;
    p_FTSMC = 3;
    epsilon_FTSMC = 100;
    
    % NFTSMC参数
    alpha_NFT = 0.5;  % >0
    bate_NFT  = 0.001;  % >0
    r1_NFT = 1.7;      % r1>r2
    r2_NFT = 1.2;     % 2>r2>1
    k1_NFT = 0.01;
    k2_NFT = 0.01;
    xd_NFT = 0;
    
    
    %% 各类初始化及调试参数设置
    % 状态初始化
    x1 = 1;             % 初始位置 x1(0) = 1 (即距离原点 1m)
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
    
    % 用于记录数据的数组
    history_x1 = zeros(1, T/dt);    % 位置
    history_x1_compare = zeros(1, T/dt);
    history_x_ave = zeros(1, T/dt);
    history_x2 = zeros(1, T/dt);    % 速度
    history_esp = zeros(1, T/dt);   % 预期位置
    history_sigma = zeros(1, T/dt); % sigma
    history_u  = zeros(1, T/dt);    % 激励相应
    history_f  = zeros(1, T/dt);    % 阻力
    history_t  = 0:dt:T-dt;         % 时间t
    history_u_compare      = zeros(1, T/dt);
    history_ulim           = zeros(1, T/dt);
    history_ulim_compare   = zeros(1, T/dt);
    
    %% 主循环数据处理代码
    for k = 1:length(history_t)
        t = history_t(k);
        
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
            step_times = [T/8, 2*T/8, 3*T/8, 4*T/8, 5*T/8, 6*T/8, 7*T/8, T];
            step_vals  = [1.0, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0, 0.0];   % 每段幅值 1 m
            exp_pos = 0;
            for i = 1:numel(step_times)
                if t >= step_times(i)
                    exp_pos = step_vals(i); 
                end
            end
        else
            exp_pos = 0;
        end
    
        if(switch_filter==0)
            % 原始估计器（直接估计）
            exp_spd = (exp_pos - exp_pos_last) / dt;
            exp_spd = bound(exp_spd, 50); 
            err_pos = x1 - exp_pos;
            err_spd = x2 - exp_spd;
            exp_pos_last = exp_pos;
            exp_acc_ave = 0;

            exp_spd_compare = (exp_pos - exp_pos_last_compare) / dt;
            exp_spd_compare = bound(exp_spd_compare, 50);
            err_pos_compare = x1_compare - exp_pos;
            err_spd_compare = x2_compare - exp_spd_compare;
            exp_pos_last_compare = exp_pos;
            exp_acc_ave_compare = 0;
        else
            % 二阶滤波器
            exp_acc_ave = wn * wn * (exp_pos-exp_pos_ave) - 2 * zeta * wn * exp_spd_ave;
            exp_spd_ave = exp_spd_ave + exp_acc_ave*dt;
            exp_pos_ave = exp_pos_ave + exp_spd_ave*dt;
            err_pos = x1 - exp_pos_ave;
            err_spd = x2 - exp_spd_ave;
            err_acc = x3 - exp_acc_ave;

            exp_acc_ave_compare = wn * wn * (exp_pos-exp_pos_ave_compare) - 2 * zeta * wn * exp_spd_ave_compare;
            exp_spd_ave_compare = exp_spd_ave_compare + exp_acc_ave_compare*dt;
            exp_pos_ave_compare = exp_pos_ave_compare + exp_spd_ave_compare*dt;
            err_pos_compare = x1_compare - exp_pos_ave_compare;
            err_spd_compare = x2_compare - exp_spd_ave_compare;
            err_acc_compare = x3_compare - exp_acc_ave_compare;
        end
    
        % 外部扰动（N·m），峰值 1.5 = 21% 峰值转矩
        if switch_force == 0
            f_dist = 0;
        else
            seg = [-0.25, 0.50, -0.75, 1.00, -1.25];
            idx = min(5, floor(t/(T/5)) + 1);
            f_dist = seg(idx) + 0.25*sin(20*t);
        end
        
        
        %% PID对比
        if(switch_compare==1)
            controler_PID()
        end

        % SMC 传统滑膜
        % controler_SMC()

        % QSMC 准滑膜
        % controler_QSMC()
    
        % ASMC 渐进滑膜
        % controler_ASMC()
    
        % TSMC 终端滑模
        % controler_TSMC()
    
        % NTSMC 非奇异终端滑模
        % controler_NTSMC()
        
        % Full-TSMC 全阶终端滑膜
        % controler_Full_SMC()
    
        % ISMC 积分滑膜
        controler_ISMC
    
        % HONFITSMC 高阶非奇异快速积分终端滑模
        % controler_HON();
    
        % STASMC 超螺旋滑膜
        % controler_STASMC();

        % FTSMC 快速中断滑膜
        % controler_NFTSMC()
    
        % NFTSMC 非奇异快速终端滑膜
        % controler_NFTSMC()

    
    
    
        %% --- D. 记录数据 ---
        % ---- 控制律输出的是"加速度"，换算成力矩 ----
        a_cmd   = u;                                        % rad/s²，控制器输出
        u_lim_k = T_peak * max(0.05, 1 - abs(x2)/w_max);    % 注意 max 下限，见 bug ②
        tau_cmd = bound(J0 * a_cmd, u_lim_k);               % 加速度 → 力矩
        history_ulim(k) = u_lim_k;

        if switch_compare == 1
            u_lim_c   = T_peak * max(0, 1 - abs(x2_compare)/w_max);
            u_compare = bound(u_compare, u_lim_c);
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
    
    end

    overshoot = max(0, -min(history_x1));          % switch_track=0：参考恒为 0
    fprintf('  超调 %.2f%% (%.4f rad)\n', 100*overshoot/abs(history_x1(1)), overshoot);
    fprintf('  实际参数: u0=%.1f b0=%.1f c=%.1f L=%.1f n=%.1f\n', u0_HON, b0_HON, c_HON, L_HON, n_HON);
    fprintf('  饱和占比 %.1f%% | 峰值力矩 %.2f N·m | 末段 std(u) %.4f | 峰值转速 %.2f rad/s (%.0f rpm)\n', ...
        100*mean(abs(history_u) >= 0.995*T_peak), max(abs(history_u)), ...
        std(history_u(end-1000:end)), max(abs(history_x2)), max(abs(history_x2))*60/(2*pi));

    % ===== 控制器对比 =====
    mH   = metrics(history_x1);
    satH = 100*mean(abs(history_u) >= 0.995*history_ulim);
    fprintf('\n===== 阶跃响应对比 =====\n');
    fprintf('  HON : 捕获 %s | 超调 %5.2f%% | RMSE %.4f | 饱和 %5.1f%% | 峰值 %.2f N·m\n', ...
        fmtc(mH.t_catch), mH.overshoot, mH.rmse, satH, max(abs(history_u)));
    if switch_compare == 1
        mP   = metrics(history_x1_compare);
        satP = 100*mean(abs(history_u_compare) >= 0.995*history_ulim_compare);
        fprintf('  PID : 捕获 %s | 超调 %5.2f%% | RMSE %.4f | 饱和 %5.1f%% | 峰值 %.2f N·m\n', ...
            fmtc(mP.t_catch), mP.overshoot, mP.rmse, satP, max(abs(history_u_compare)));
    end


    fprintf('  x1(0)=%.4f | band=%.4f | J_real=%.3f | T_peak=%.2f | max|u|=%.3f\n', ...
    history_x1(1), mH.band, J_real, T_peak, max(abs(history_u)));
    fprintf('  物理下限 = %.4f s（若实测小于它，说明模型参数不对）\n', ...
    2*sqrt((abs(history_x1(1))-mH.band)/(T_peak/J_real)));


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

    % SMC 传统滑膜
    function controler_SMC()
        sigma = err_spd + c_SMC * err_pos; 
        u = -c_SMC * err_spd - rho_SMC * sign(sigma); 
    end

    % QSMC 准滑膜
    function controler_QSMC()
        
        sigma = err_spd + c * err_pos; 
        u = -c * err_spd - rho_QSMC * sat(sigma,width_QSMC); 
    end

    % ASMC 渐进滑膜
    function controler_ASMC()
        sigma = err_spd + c_ASMC * err_pos;
        sigma_s = (sigma-last_sigma_ASMC)/dt + c_bar_ASMC*sigma;
        last_sigma_ASMC=sigma;
        % 原版
        % v_ASMC = - c_ASMC * c_bar_ASMC * err_spd ...
        %     - (c_ASMC + c_bar_ASMC) * u ...
        %     - (L_bar_ASMC + (c_ASMC + c_bar_ASMC) * L_ASMC + alpha_ASMC/sqrt(2))*sign(sigma_s + c_bar_ASMC * sigma);
        % 平滑改进
        v_ASMC = - c_ASMC * c_bar_ASMC * err_spd ...
            - (c_ASMC + c_bar_ASMC) * u ...
            - (L_bar_ASMC + (c_ASMC + c_bar_ASMC) * L_ASMC + alpha_ASMC/sqrt(2))*sat(sigma_s + c_bar_ASMC * sigma, width_ASMC);
        u = u + dt * v_ASMC;
    end

    % TSMC 终端滑模
    function controler_TSMC()
        % 简单到达律形式
        % lambda_TSMC = q_TSMC / p_TSMC;
        % sigma = err_spd + c_TSMC * power(abs(err_pos), lambda_TSMC) * sign(err_pos);
        % % u = -rho_TSMC * sign(sigma);
        % u = -rho_TSMC * sat(sigma, width_TSMC);

        % 完整到达律:等效控制+切换控制
        lambda_TSMC = q_TSMC / p_TSMC;
        sigma = err_spd + c_TSMC * power(abs(err_pos), lambda_TSMC) * sign(err_pos);
        u_eq = -power(abs(err_pos), lambda_TSMC-1) * sign(err_pos) * B_TSMC * c_TSMC * lambda_TSMC * err_spd;
        % 原版
        % u_n = -B_TSMC * (L_TSMC + abs(u_eq)) * sign(sigma,width);
        % 平滑改进
        u_n = -B_TSMC * (L_TSMC + abs(u_eq)) * sat(sigma,width_TSMC);
        u = u_eq + u_n;
    end

    % NTSMC 非奇异终端滑模
    function controler_NTSMC()
        % 严格来说，NTSMC性能可能不如普通终端滑模，他是为了根除err_pos趋近于0时产生的奇异性，牺
        % 牲了部分逼近能力，且仿真环境过于理性，不会有实际的阻力、误差、执行器饱和上限等问题。
        lambda_NTSMC = p_NTSMC / q_NTSMC;
        sigma = power(abs(err_spd), lambda_NTSMC) * sign(err_spd) + c_NTSMC * err_pos;
        u_eq = -power(abs(err_spd), 2-lambda_NTSMC) * B_NTSMC * c_NTSMC / lambda_NTSMC;
        % 原版
        % u_n = -B_NTSMC * (L_NTSMC + abs(u_eq)) * sign(sigma,width);
        % 平滑改进
        u_n = -B_NTSMC * (L_NTSMC + abs(u_eq)) * sat(sigma,width_NTSMC);
        u = u_eq + u_n;
    end
    
    % Full-TSMC 全阶终端滑膜
    function controler_Full_SMC()
        % 意在解决TSMC的奇异性和震颤问题
        a1_Full = a_Full/(2-a_Full);
        a2_Full = a_Full;
        err_acc = (err_spd - err_spd_last_Full)/dt;
        err_spd_last_Full = err_spd;
        sigma = err_acc + ...
                c2_Full * power(abs(err_spd), a2_Full) * sign(err_spd) + ...
                c1_Full * power(abs(err_pos), a1_Full) * sign(err_pos);
        u_eq = -(c2_Full * power(abs(err_spd), a2_Full) * sign(err_spd) + c1_Full * power(abs(err_pos), a1_Full) * sign(err_pos)) / B_Full;
        u_n_temp = u_n_temp + (Dx+1) * sat(sigma,width) * dt;
        u_n = -u_n_temp / B_Full;
        u = u_eq+u_n;
    end

    % ISMC 积分滑膜
    function controler_ISMC()
        % ISMC面对阶跃信号效果明显要更强，算是一个比较满意的控制算法，不论是阶跃信号还是连续信号效果都可以
        % ISMC的特性，他跟踪效果是比较好的，可以适应比较激进的高跟随滤波器，如wn=100，zeta=0.8
        sigma = err_spd + c_ISMC * err_pos; 
        u2_ISMC = c2_ISMC * sigma;
        z_ISMC = z_ISMC + u2_ISMC * dt;
        s_ISMC = sigma - z_ISMC;
        % 原版
        u1_ISMC = rho_ISMC * sign(s_ISMC);
        % 平滑改进
        % u1_ISMC = rho_ISMC * sat(s_ISMC,width_ISMC);
        u = -(u1_ISMC + u2_ISMC);
    end

    % HONFITSMC 高阶非奇异快速积分终端滑模
    function controler_HON()
        % 必须开估计器，否则不收敛
        % 需要额外时间收敛，收敛时间越长效果越好
        s0_HON = err_pos;
        func_HON_data = func_HON(s0_HON,err_spd,u0_HON,b0_HON,c0_HON);
        func_HON_temp = bound(func_HON_temp + func_HON_data * dt,v_env);
        s1_HON = err_spd + c_HON * s0_HON + func_HON_temp;
        sigma=s1_HON;
        u = -(-exp_acc_ave + func_HON_data)/b_HON ...
            -(n_HON+L_HON) * sat(s1_HON,width) ...
            -lambda1_HON * power(abs(s1_HON), e_HON) * sign(s1_HON) ...
            -lambda2_HON * s1_HON;
    end

    function controler_MFTSMC()
        sigma = err_pos + sig(gamma,err_pos)/alpha + sig(p/q,err_spd)/beta;
        u_eq = -(1 + sig(gamma-1,err_pos) * gamma / alpha) * sig(2-p/q,err_spd) * beta *q /p;
        u_re = -(eta + rho) * sign(sigma);
        u = exp_acc_ave u_eq + u_re;
    end

    function data = sig(a,b)
        data = power(abs(b), a) * sign(b);
    end
    % STASMC 超螺旋滑膜
    function controler_STASMC()
            sigma = err_spd + c_STA * err_pos;
            % 原版
            % w_STA = w_STA + b_SAT * sign(sigma) * dt;
            % u = - c_STA * sqrt(abs(sigma)) * sign(sigma) - w_STA;
            % 平滑改进
            w_STA = w_STA + b_SAT * sat(sigma, width_STA) * dt;
            u = - c_STA * sqrt(abs(sigma)) * sat(sigma, width_STA) - w_STA;
    end

    % FTSMC 快速中断滑膜
    function controler_FTSMC()
        sigma = err_spd + c_FTSMC * err_pos + c2_FTSMC * power( abs(err_pos), q_FTSMC/p_FTSMC) * sign(err_pos); 
        % 原版
        % u = - power(b_FTSMC, -1) * ...
        %     (c_FTSMC * err_spd + c2_FTSMC * sign(err_pos) * power(abs(max(err_pos,0.05)), q_FTSMC / p_FTSMC - 1) * err_spd + epsilon_FTSMC * sign(sigma));
        % 平滑改进
        u = - power(b_FTSMC, -1) * ...
            (c_FTSMC * err_spd + c2_FTSMC * sign(err_pos) * power(abs(max(err_pos,0.05)), q_FTSMC / p_FTSMC - 1) * err_spd + epsilon_FTSMC * sat(sigma,width_FTSMC));
    end

    % NFTSMC 非奇异快速终端滑膜
    function controler_NFTSMC()
        sigma = err_pos ...
            + alpha_NFT*power(abs(err_pos),r1_NFT)*sign(err_pos) ...    % 远端加速
            + bate_NFT*power(abs(err_spd),r2_NFT)*sign(err_spd);        % 防超调
        u = - (1+alpha_NFT*r1_NFT*power(abs(err_pos),r1_NFT-1)) * power(abs(err_spd),2-r2_NFT) * sign(err_spd) / (bate_NFT * r2_NFT) ...
            - k1_NFT * sign(sigma) ...
            - k2_NFT * sigma ...
            + (err_spd - xd_NFT) / dt;
        xd_NFT = err_spd;
    end


    %% 调试函数
    
    % 期望位置和实际位置对比
    function draw_cur_target()
        figure('Name', '控制效果图', 'Position', [100 100 800 600]); hold on;
        plot(history_t, history_esp,   'r-', 'LineWidth', 2, 'DisplayName', '目标位置 x_{exp}');
        plot(history_t, history_x_ave, 'b-', 'LineWidth', 2, 'DisplayName', '滤波后预期位置 x_{ave}');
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
        % 理论数据分析
        % d_ae = history_x_ave - history_esp;
        % d_ax = history_x1  - history_x_ave;
        % fprintf('  滤波器 wn=%.1f, zeta=%.2f → 理论群延迟 %.4f s\n', wn, zeta, 2*zeta/wn);
        % fprintf('  |x_ave - x_exp|: rms %.4f m | |x1 - x_ave|: rms %.4f m\n', ...
        %         sqrt(mean(d_ae.^2)), sqrt(mean(d_ax.^2)));
        % 
        % d1 = finddelay(history_esp,   history_x_ave) * dt;   % x_ave 相对 exp 的滞后
        % d2 = finddelay(history_x_ave, history_x1)    * dt;   % x1   相对 x_ave 的滞后
        % d3 = finddelay(history_esp,   history_x1)    * dt;   % x1   相对 exp 的滞后
        % fprintf('  时延分解: exp→x_ave %+.4f | x_ave→x1 %+.4f | exp→x1 %+.4f s\n', d1, d2, d3);

        % ===== 调试参数 =====
        change_rate = 10;       % 误差变化率阈值 (1/s)，超过视为剧烈瞬态
        band_ratio  = 0.01;     % 相对带宽：5% × 参考峰值幅值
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
        % jump_sz = esp_aligned(step_starts) - esp_aligned(step_starts - 1);
        % fprintf('    检出阶跃 %d 个，幅值: '); fprintf('%+.2f ', jump_sz); fprintf('\n');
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

        fprintf(['>>> 捕获 %s | 有效RMSE %.4f m | 时延 %s | 阶跃逼近 %s' ...
                 ' | band %.3f m, hold %.2f s\n'], ...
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
            'DisplayName', sprintf('±%.0f%% 带 (%.3f m)', band_ratio*100, band));
        yline(-band, 'r--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
        yline(0, 'k-', 'LineWidth', 0.5, 'HandleVisibility', 'off');
        if ~isnan(t_catch)
            plot([t_catch t_catch], [-ymax ymax], 'c--', 'LineWidth', 1.5, ...
                'DisplayName', sprintf('捕获时刻 %.2f s', t_catch));
        end

        ylim([-ymax, ymax]);
        xlabel('时间 (s)'); ylabel('误差 (m)');
        title(sprintf('捕获 %s | 有效RMSE %.4f m | 时延 %s | 阶跃逼近 %s', ...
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
        plot(history_t, history_u, 'r-', 'LineWidth', 2);hold on;
        plot(history_t, -history_f, 'g-', 'LineWidth', 2);
        title('控制输入 u(t)');
        xlabel('时间 (s)');
        ylabel('力矩');
        legend('驱动力 u', '扰动力 f', 'Location', 'best');
        grid on;
    end
    
    % 调试sigma收敛 及 相轨迹函数
    function draw_sigma_track()
        %% signa收敛曲线 及 滑模面逼近轨迹
        figure('Name', 'SMC 滑模面运动状态', 'Position', [100 100 800 600]);
        % 图1：位置和速度收敛曲线
        subplot(2,1,1);
        plot(history_t, history_sigma, 'w-', 'LineWidth', 2);
        title('sigma 收敛曲线');
        xlabel('时间 (s)');
        ylabel('状态量');
        grid on;
        
        % 图2：相轨迹
        subplot(2,1,2);
        % 理想轨迹
        x1_line = linspace(min(min(history_x1),-0.5), max(max(history_x1),0.5), 100); 
        x2_line_SMC = -c * x1_line; 
        x2_line_TSMC = -c * sqrt(abs(x1_line)) .* sign(x1_line);
        plot(x1_line, x2_line_SMC, 'r--', 'LineWidth', 1.5); hold on;
        plot(x1_line, x2_line_TSMC, 'b--', 'LineWidth', 1.5); hold on;
        % 实际轨迹
        plot(history_x1, history_x2, 'w-', 'LineWidth', 2);
        title('sigma 轨迹');
        xlabel('x1 (位置)');
        ylabel('x2 (速度)');
        legend('理想滑模面 (x_2 = -c x_1)', ...
            '理想滑模面 (x_2 = -c x_1^{0.5} sign(x_1))', ...
            '实际相轨迹', 'Location', 'best');
        grid on;
    end



    %% 功能函数

    % 斜坡函数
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

        m.t_all     = Ts;                          % 每段的调节时间
        m.t_catch   = mean(Ts(~isnan(Ts)));        % 平均
        m.overshoot = max(OS(~isnan(OS)));         % 最差
        m.band      = band;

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
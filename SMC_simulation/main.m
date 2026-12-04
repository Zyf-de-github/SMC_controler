
%% main.m
% SMC模块化仿真主程序
% 当前版本：HON控制器独立运行
%
% 主程序负责：
% 1. 加载仿真配置
% 2. 初始化各模块
% 3. 生成参考轨迹和扰动
% 4. 计算滤波与误差
% 5. 调用HON控制器
% 6. 执行器与物理模型更新
% 7. 数据记录与绘图

clear;
clc;
close all;
addpath(genpath(pwd));


cfg.sim        = config_simulation();
cfg.physics    = config_physics();
cfg.signal     = config_signal();
cfg.filter     = config_filter();
cfg.controller = config_controller();
cfg.noise      = config_noise();
cfg.debug      = config_debug();

sim     = cfg.sim;
physics = cfg.physics;
noise   = cfg.noise;

dt = sim.dt;
N  = sim.N;
t  = sim.time;


data.time = t;
data.ref_pos = zeros(1,N);
data.pos = zeros(1,N);
data.pos_cmp = zeros(1,N);
data.spd = zeros(1,N);
data.acc = zeros(1,N);
data.err_pos = zeros(1,N);
data.err_spd = zeros(1,N);
data.exp_pos_ave = zeros(1,N);
data.exp_spd_ave = zeros(1,N);
data.exp_acc_ave = zeros(1,N);
data.sigma = zeros(1,N);
data.u = zeros(1,N);
data.tau = zeros(1,N);
data.tau_limit = zeros(1,N);
data.disturbance = zeros(1,N);


for i = 1:2

    rng(1); % 随机数

    if i==1
        % test_controller = controller_HON(physics);

        test_controller = controller_ISMC(physics);

        % test_controller = controller_NFTSMC(physics);

        % test_controller = controller_TSMC(physics);

        % test_controller = controller_PID(physics);
    else
        % test_controller = controller_HON(physics);

        % test_controller = controller_ISMC(physics);

        test_controller = controller_NFTSMC(physics);

        % test_controller = controller_TSMC(physics);

    end
    
    test_state = test_controller.init_state();

    filter_state.exp_pos_last = 0;
    filter_state.exp_pos_ave  = 0;
    filter_state.exp_spd_ave  = 0;
    
    % 将信号配置中的滤波开关传递给滤波器
    filter_cfg = cfg.filter;
    filter_cfg.enable = cfg.signal.filter_enable;

    x.x1 = 0;
    x.x2 = 0;
    x.x3 = 0;
    
    fprintf('\n开始仿真...\n');
    
    for k = 1:N
        tk = t(k);
        
        % 预期位置
        exp_pos = generate_reference(tk, sim, cfg.signal);  
    
        % 外界扰动
        f_dist = generate_disturbance(tk, sim, cfg.signal); 
    
        % 滤波器滤波
        [filter_data, filter_state] = update_filter_error(x, exp_pos, dt, filter_cfg, filter_state);
    
        % 控制器
        input.err_pos = filter_data.err_pos + noise.pos * randi([-1,1]);
        input.err_spd = filter_data.err_spd + noise.spd * randi([-1,1]);
        input.exp_acc_ave = filter_data.exp_acc_ave;
    
    
        % 控制器计算
        [output, test_state, test_debug] = test_controller.step(input, test_state, dt);
    
        % 滑模面
        sigma = test_debug.sigma;
    
        % 控制器输出：加速度指令 rad/s^2
        u = output.u;
    
        % 根据当前转速计算可用转矩
        % u_lim = physics.T_peak * max(0.05, 1 - abs(x.x2)/physics.w_max); % 物理参数预估
        u_lim = physics.T_stall * max(0.05, 1 - abs(x.x2)/physics.w_max);  % 根据DM4310性能图推断
        % 加速度指令转换为转矩指令
        tau_cmd = bound_local(physics.J0 * u, u_lim);
    
        % 数据记录
        if i==1
            data.pos_cmp(k)=x.x1;
        else
            data.ref_pos(k) = exp_pos;
            data.pos(k) = x.x1;
            data.spd(k) = x.x2;
            data.acc(k) = x.x3;
            data.err_pos(k) = filter_data.err_pos;
            data.err_spd(k) = filter_data.err_spd;
            data.exp_pos_ave(k) = filter_data.exp_pos_ave;
            data.exp_spd_ave(k) = filter_data.exp_spd_ave;
            data.exp_acc_ave(k) = filter_data.exp_acc_ave;
            data.sigma(k) = sigma;
            data.u(k) = u;
            data.tau(k) = tau_cmd;
            data.tau_limit(k) = u_lim;
            data.disturbance(k) = f_dist;
        end
    
        % 二阶运动模型
        x1_dot = x.x2;
    
        x2_dot = (tau_cmd ...
            - physics.b_visc*x.x2 ...
            - physics.T_c*sign(x.x2) ...
            + f_dist) / physics.J_real;
    
        % 显式Euler积分
        x.x1 = x.x1 + x1_dot * dt;
        x.x2 = x.x2 + x2_dot * dt;
    
        % 保存当前加速度，供下一次滤波误差计算使用
        x.x3 = x2_dot;
    
        % 数值有效性检查
        if ~isfinite(x.x1) || ~isfinite(x.x2) || ~isfinite(u)
            error('仿真在第 %d 步出现 NaN 或 Inf！', k);
        end
    
    
    end
end

if cfg.signal.filter_enable == 1
    eva_delay = evaluation_delay(data.exp_pos_ave, data.pos, dt);
    eva_MAE = evaluation_MAE(data.exp_pos_ave, data.pos, eva_delay, dt);
    [eva_step_t,eva_step_MAR] = evaluation_step_MAE(data.exp_pos_ave, data.pos, dt);
else
    eva_delay = evaluation_delay(data.ref_pos, data.pos, dt);
    eva_MAE = evaluation_MAE(data.ref_pos, data.pos, eva_delay, dt);
    [eva_step_t,eva_step_MAR] = evaluation_step_MAE(data.ref_pos, data.pos, dt);
end

metrics = evaluate_performance(data);
fprintf('\n');
fprintf('========== HON 性能评价指标 ==========\n');
fprintf('时延：                  %.3f\n', eva_delay);
fprintf('时延后平均MAE：         %.3f\n', rad2deg(eva_MAE));
fprintf('\n');
fprintf('平均收敛时间t：         %.3f\n', eva_step_t);
fprintf('去阶跃平均MAE：         %.3f\n', rad2deg(eva_step_MAR));
fprintf('\n');
fprintf('转矩饱和率：            %.3f %%\n', metrics.SaturationRatio);
fprintf('平均绝对转矩：          %.3f N*m\n', metrics.MeanAbsTorque);
fprintf('最大绝对转矩：          %.3f N*m\n', metrics.MaxAbsTorque);
fprintf('转矩接近限幅比例：      %.3f %%\n', metrics.NearSaturationRatio);

% fprintf('最大位置绝对值：%.6f\n', max(abs(data.pos)));
% fprintf('最大速度绝对值：%.6f rad/s\n', max(abs(data.spd)));
% fprintf('最大加速度指令：%.6f rad/s^2\n', max(abs(data.u)));
% fprintf('最大实际转矩：%.6f N*m\n', max(abs(data.tau)));
% fprintf('最大滑模面绝对值：%.6f\n', max(abs(data.sigma)));


%  9. 绘图
if cfg.debug.switch==0
    figure('Name','模块化仿真结果', 'Position',[100 100 1000 750]);
    % 位置跟踪
    subplot(1,1,1);
    plot(data.time, rad2deg(data.ref_pos), 'r--', 'LineWidth',1.5);hold on;
    plot(data.time, rad2deg(data.pos_cmp), 'Color', [0.3 0.6 0.3], 'LineWidth',1.5);hold on;
    plot(data.time, rad2deg(data.pos), 'Color', [0.1 0.6 0.8], 'LineWidth',1.5);hold on;
    plot(data.time, rad2deg(data.exp_pos_ave), 'Color', [0.5 0.5 0.5], 'LineWidth',1.5);
    xlabel('Time (s)');
    ylabel('角度');
    title('位置跟踪');
    legend('参考位置', 'PID对比', '实际位置', '滤波后位置');
    grid on;
else

    figure('Name','模块化仿真结果', 'Position',[100 100 1000 750]);
    % 位置跟踪
    subplot(3,2,1);
    plot(data.time, rad2deg(data.ref_pos), 'r--', 'LineWidth',1.5);hold on;
    plot(data.time, rad2deg(data.pos_cmp), 'Color', [0.3 0.6 0.3], 'LineWidth',1.5);hold on;
    plot(data.time, rad2deg(data.pos), 'Color', [0.1 0.6 0.8], 'LineWidth',1.5);hold on;
    plot(data.time, rad2deg(data.exp_pos_ave), 'Color', [0.5 0.5 0.5], 'LineWidth',1.5);
    xlabel('Time (s)');
    ylabel('角度');
    title('位置跟踪');
    legend('参考位置', 'PID对比', '实际位置', '滤波后位置');
    grid on;
    
    % 速度
    subplot(3,2,2);
    plot(data.time, data.spd, 'LineWidth',1.5);
    xlabel('Time (s)');
    ylabel('Speed (rad/s)');
    title('速度响应');
    grid on;
    
    
    % 位置误差
    subplot(3,2,3);
    plot(data.time, rad2deg(data.pos - data.ref_pos), 'LineWidth',1.5);
    xlabel('Time (s)');
    ylabel('角度误差');
    title('位置误差');
    grid on;
    
    
    % 滑模面
    subplot(3,2,4);
    plot(data.time, data.sigma, 'LineWidth',1.5);
    xlabel('Time (s)');
    ylabel('\sigma');
    title('滑模面');
    grid on;
    
    
    % 控制器加速度输出
    subplot(3,2,5);
    plot(data.time, data.u, 'LineWidth',1.5);
    xlabel('Time (s)');
    ylabel('Acceleration command');
    title('控制器输出');
    grid on;
    
    
    % 实际施加转矩
    subplot(3,2,6);
    plot(data.time, data.tau, 'LineWidth',1.5);hold on;
    plot(data.time, data.tau_limit, 'r--');
    plot(data.time, -data.tau_limit, 'r--');
    xlabel('Time (s)');
    ylabel('Torque (N*m)');
    title('实际转矩与限幅');
    legend('实际转矩','转矩上限','转矩下限');
    grid on;
end


%% =========================================================
%  局部函数
% ==========================================================

function y = bound_local(x, limit)

    if x > limit
        y = limit;

    elseif x < -limit
        y = -limit;

    else
        y = x;
    end

end

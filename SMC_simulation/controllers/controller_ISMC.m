function controller = controller_ISMC(physics)
% CONTROLLER_ISMC
% ISMC 积分滑模控制器模块
%
% 调用方式：
%   controller = controller_ISMC(physics);
%   state = controller.init_state();
%   [output,state,debug] = controller.step(input,state,dt);
%
% input 字段：err_pos / err_spd / exp_acc_ave
% output 字段：u（加速度指令 rad/s^2）

    % 1. 控制器参数
    param.c      = 40;                     % 滑模面斜率，与 HON 的 c 对齐
    param.c2     = 130;                     % 积分项增益
    param.rho    = physics.d_acc + 400;     % 切换增益，须大于扰动上界 d_acc
    param.width  = 10;                       % 边界层厚度
    param.z_max  = 10;                       % 积分限幅（抗饱和），inf 关闭
    param.use_ff = 0;                       % 1: 加参考加速度前馈 / 0: 原版

    % 2. 控制器基本信息
    controller.name  = 'ISMC';
    controller.param = param;

    % 3. 状态初始化
    controller.init_state = @init_state;

    % 4. 控制计算
    controller.step = @step;


    % ===== 内部函数 =====

    function state = init_state()
        state.z = 0;
    end


    function [output, state, debug] = step(input, state, dt)

        err_pos = input.err_pos;
        err_spd = input.err_spd;
        exp_acc = input.exp_acc_ave;

        % 线性滑模面
        sigma = err_spd + param.c * err_pos;
        % 积分项
        u2 = param.c2 * sigma;
        state.z = bound_local(state.z + u2*dt, param.z_max);
        % 积分滑模面
        s = sigma + state.z;
        % 切换项（原版用 sign，此处用边界层平滑）
        u1 = param.rho * sat_local(s, param.width);
        % ---- 控制律 ----
        if param.use_ff == 1
            u = exp_acc - (u1 + u2);       % 带参考前馈
        else
            u = -(u1 + u2);                % 与原 SMC.m 完全一致
        end

        output.u = u;

        % 调试信息
        debug.sigma = sigma;
        debug.s     = s;
        debug.u1    = u1;
        debug.u2    = u2;
        debug.z     = state.z;
    end

end


% 饱和边界层函数
function data = sat_local(x, width)
    if width == 0
        error('ISMC控制器：width不能为0。');
    end
    if x >= width
        data = 1;
    elseif x <= -width
        data = -1;
    else
        data = x / width;
    end
end


% 限幅函数
function data = bound_local(x, value)
    if x > value
        data = value;
    elseif x < -value
        data = -value;
    else
        data = x;
    end
end
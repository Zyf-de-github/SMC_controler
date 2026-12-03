function controller = controller_PID(physics)
% CONTROLLER_PID
% PID 控制器模块（位置 P + 速度 D + 积分 I）
%
% 调用方式：
%   controller = controller_PID(physics);
%   state = controller.init_state();
%   [output,state,debug] = controller.step(input,state,dt);
%
% input 字段：err_pos / err_spd / exp_acc_ave
% output 字段：u（加速度指令 rad/s^2）

    % 1. 控制器参数
    param.Kp    = 3200;     % 位置增益
    param.Ki    = 10;       % 积分增益
    param.Kd    = 100;      % 速度（微分）增益
    param.z_max = 100;        % 积分限幅（抗饱和）

    % 2. 控制器基本信息
    controller.name  = 'PID';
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

        % 积分项（抗积分饱和）
        state.z = bound_local(state.z + err_pos*dt, param.z_max);

        % 三项
        u_p = param.Kp * err_pos;
        u_i = param.Ki * state.z;
        u_d = param.Kd * err_spd;

        % 控制律：误差定义为 x - ref，正值表示"超前"，所以整体取负
        u = -(u_p + u_i + u_d) + exp_acc;

        output.u = u;

        % 调试信息
        debug.sigma = 0;
        debug.s     = 0;
        debug.u1    = 0;
        debug.u2    = 0;
        debug.z     = 0;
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
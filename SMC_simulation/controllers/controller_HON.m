
function controller = controller_HON(physics)
% CONTROLLER_HON
% HONFITSMC 控制器模块
%
% 参数配置、状态初始化、控制算法全部封装在本文件中。
%
% 调用方式：
% controller = controller_HON(physics);
% state = controller.init_state();
% [output,state,debug] = controller.step(input,state,dt);

    % 1. 控制器参数
    param.u0 = 300;
    param.b0 = 20;

    param.L = physics.d_acc + 400;
    param.n = 0.3;

    param.lambda1 = 50;
    param.lambda2 = 5;

    param.c = 200;

    param.width = 10;
    param.b = 1;
    param.e = 0.8;
    param.c0 = 0.8;

    param.v_env = physics.w_max;

    % 2. 控制器基本信息
    controller.name = 'HON';
    controller.param = param;

    % 3. 状态初始化函数
    controller.init_state = @init_state;

    % 4. 控制计算函数
    controller.step = @step;


    % ===== 内部函数 =====

    function state = init_state()

        state.func_HON_temp = 0;

    end


    function [output, state, debug] = step(input, state, dt)

        % 读取输入
        err_pos = input.err_pos;
        err_spd = input.err_spd;
        exp_acc_ave = input.exp_acc_ave;

        % HON 中间计算
        s0_HON = err_pos;

        func_HON_data = func_HON( ...
            s0_HON, err_spd, ...
            param.u0, param.b0, param.c0);

        % 积分状态更新
        state.func_HON_temp = bound_local( ...
            state.func_HON_temp + func_HON_data * dt, ...
            param.v_env);

        % 滑模面
        s1_HON = err_spd ...
               + param.c * s0_HON ...
               + state.func_HON_temp;

        sigma = s1_HON;

        % 控制律
        u = -(param.c * err_spd -exp_acc_ave + func_HON_data) / param.b ...
            -(param.n + param.L) * sat_local(s1_HON, param.width) ...
            -param.lambda1 * power(abs(s1_HON), param.e) * sign(s1_HON) ...
            -param.lambda2 * s1_HON;

        % 输出
        output.u = u;

        % 调试信息
        % debug.s0_HON = s0_HON;
        % debug.func_HON_data = func_HON_data;
        % debug.func_HON_temp = state.func_HON_temp;
        % debug.s1_HON = s1_HON;
        debug.sigma = sigma;

    end

end


% HON 中间计算函数
function data = func_HON(value, value_dot, u0, b0, c0)

    r0 = c0 / (2 - c0);

    func1 = u0 * sign(value) ...
        * power(abs(log(value + power(1 + value * value, 0.5))), r0) ...
        * power(1 + value * value, 0.5);

    func2 = b0 * power(abs(value_dot), c0) ...
        * sign(value_dot) ...
        * power(1 + value * value, (1 - c0) / 2);

    func3 = -value * value_dot * value_dot ...
        * power(1 + value * value, -1);

    data = func1 + func2 + func3;

end


% 饱和边界层函数
function data = sat_local(x, width)
    if width == 0
        error('HON控制器：width不能为0。');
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

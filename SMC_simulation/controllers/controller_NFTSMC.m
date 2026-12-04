function controller = controller_NFTSMC(physics)
% CONTROLLER_NFTSMC
% 非奇异快速终端滑模控制器模块（单轴退化版）
%
% 参考：Xu, Chen, Wu, "Study of Nonsingular Fast Terminal Sliding-Mode
%       Fault-Tolerant Control", IEEE TIE 2015, 式 (16)(18)-(20)
%
% 退化条件：n=1, G_H=1（G_H⁺=1）, G_F=0（无故障）, f(x)=0（无摩擦）
%
% 调用方式：
%   controller = controller_NFTSMC(physics);
%   state = controller.init_state();
%   [output,state,debug] = controller.step(input,state,dt);
%
% input 字段：err_pos / err_spd / exp_acc_ave
% output 字段：u（加速度指令 rad/s^2）

    % 1. 控制器参数
    param.p      = 9;                  % 正奇数
    param.q      = 7;                  % 正奇数，1 < p/q < 2
    param.gamma  = 1.8;                % > p/q
    param.alpha  = 1;                  % 位置终端项增益
    param.beta   = 125;                % 速度终端项增益
    param.eta    = 500;                % 切换常数裕度
    param.rho    = physics.d_acc;      % 不确定性上界 |d|max
    param.width  = 0.015;              % 边界层厚度（0 则退回 sign）
    param.use_ff = 0;                  % 1: 加参考加速度前馈

    % 2. 控制器基本信息
    controller.name  = 'NFTSMC';
    controller.param = param;

    % 3. 状态初始化（无状态）
    controller.init_state = @init_state;

    % 4. 控制计算
    controller.step = @step;


    % ===== 内部函数 =====

    function state = init_state()
        state.unused = 0;
    end


    function [output, state, debug] = step(input, state, dt)

        e       = input.err_pos;
        ed      = input.err_spd;
        exp_acc = input.exp_acc_ave;

        lam = param.p / param.q;       % = 1.2857

        % 滑模面
        sigma = e ...
              + sig(param.gamma, e)  / param.alpha ...
              + sig(lam,         ed) / param.beta;

        % 等效控制：f=0, G_F=0, G_H⁺=1
        term1 = sig(2 - lam, ed) * param.beta * (param.q / param.p);
        % u_eq  = -(1 + sig(param.gamma - 1, e) * param.gamma / param.alpha) * term1;
        u_eq = -(1 + (param.gamma / param.alpha) * abs(e)^(param.gamma - 1)) * term1;
        % 切换控制
        if param.width > 0
            u_re = -(param.eta + param.rho) * sat_local(sigma, param.width);
        else
            u_re = -(param.eta + param.rho) * sign(sigma);
        end

        % 控制律
        if param.use_ff == 1
            u = exp_acc + u_eq + u_re;
        else
            u = u_eq + u_re;
        end

        output.u = u;

        % 调试信息
        debug.sigma = sigma;
        % debug.u_eq  = u_eq;
        % debug.u_re  = u_re;
        % debug.term1 = term1;
    end

end


% 幂符号函数：sig^a(b) = |b|^a * sign(b)
function data = sig(a, b)
    data = power(abs(b), a) * sign(b);
end


% 饱和边界层函数
function data = sat_local(x, width)
    if width == 0
        error('NFTSMC控制器：width不能为0。');
    end
    if x >= width
        data = 1;
    elseif x <= -width
        data = -1;
    else
        data = x / width;
    end
end
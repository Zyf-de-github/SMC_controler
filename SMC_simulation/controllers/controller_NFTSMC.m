function controller = controller_NFTSMC(physics)
% CONTROLLER_NFTSMC
% 非奇异快速终端滑模控制器模块（单轴退化版，无执行器故障）
%
% 参考：Xu, Chen, Wu, "Study of Nonsingular Fast Terminal Sliding-Mode
%       Fault-Tolerant Control", IEEE TIE 2015, 式 (16)(18)-(20)
%
% 退化条件：n=1, k=1, G_H=1（G_H⁺=1），G_F=0（无故障），f(x)=0
%
% 调用方式：
%   controller = controller_NFTSMC(physics);
%   state = controller.init_state();
%   [output,state,debug] = controller.step(input,state,dt);
%
% input 字段：err_pos / err_spd / exp_acc_ave
% output 字段：u（加速度指令 rad/s^2）

    % 1. 控制器参数
    param.p      = 9;                    % 正奇数
    param.q      = 7;                    % 正奇数，1 < p/q < 2
    param.gamma  = 1.4;                  % > p/q
    param.alpha  = 1;                    % 位置终端项增益
    param.beta   = 1.2;                  % 速度终端项增益
    param.eta    = 1;                    % 切换常数裕度
    param.rho    = physics.d_acc;        % 不确定性上界（=75）
    param.width  = 0.2;                  % 边界层厚度
    param.use_ff = 1;                    % 1: 加参考加速度前馈

    % 2. 控制器基本信息
    controller.name  = 'NFTSMC';
    controller.param = param;

    % 3. 状态初始化（本控制器无状态）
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

        lam = param.p / param.q;      % = 1.286，注意是 p/q

        % ---- 滑模面 (16) ----
        s = e + (1/param.alpha) * sigpow(e,  param.gamma) ...
              + (1/param.beta)  * sigpow(ed, lam);

        % ---- 等效控制 (19) ----
        c1 = param.beta * (1/lam) * sigpow(ed, 2 - lam);
        c2 = (1/param.alpha) * param.gamma * sigpow(e, param.gamma - 1) * c1;
        u_eq = -(c1 + c2);

        % ---- 切换控制 (20) ----
        u_re = -(param.eta + param.rho) * sat_local(s, param.width);

        % ---- 控制律 (18) ----
        if param.use_ff == 1
            u = exp_acc + u_eq + u_re;
        else
            u = u_eq + u_re;
        end

        output.u = u;

        % 调试信息
        debug.sigma    = s;
        debug.u_eq = u_eq;
        debug.u_re = u_re;
        debug.lam  = lam;
    end

end


% 逐元素幂符号函数：sig^a(x) = |x|^a * sign(x)
function y = sigpow(x, a)
    y = power(abs(x), a) * sign(x);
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
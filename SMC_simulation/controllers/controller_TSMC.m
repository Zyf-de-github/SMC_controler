function controller = controller_TSMC(physics)
% CONTROLLER_TSMC
% TSMC 终端滑模控制器模块
%
% 调用方式：
%   controller = controller_TSMC(physics);
%   state = controller.init_state();
%   [output,state,debug] = controller.step(input,state,dt);
%
% input 字段：err_pos / err_spd / exp_acc_ave
% output 字段：u（加速度指令 rad/s^2）

    % 1. 控制器参数
    param.p      = 5;                    % 终端滑模指数（奇数）
    param.q      = 3;                    % 终端滑模指数（奇数，q < p）
    param.c      = 30;                  % 终端滑模系数
    param.B      = 1;                    % 控制增益
    param.L      = physics.d_acc + 800;   % 切换增益，须大于扰动上界
    param.width  = 10;                    % 边界层厚度
    param.e_eps  = 1e-4;                 % 奇异点保护：|e| 下限

    % 2. 控制器基本信息
    controller.name  = 'TSMC';
    controller.param = param;

    % 3. 状态初始化
    controller.init_state = @init_state;

    % 4. 控制计算
    controller.step = @step;


    % ===== 内部函数 =====

    function state = init_state()
        state.unused = 0;        % 无状态，占位保持接口一致
    end


    function [output, state, debug] = step(input, state, dt)

        err_pos = input.err_pos;
        err_spd = input.err_spd;

        lam = param.q / param.p;

        % 奇异点保护：|e| 取一个下限，避免 power(|e|, lam-1) 发散
        ae = max(abs(err_pos), param.e_eps);
        sg = sign(err_pos);

        % 终端滑模面
        sigma = err_spd + param.c * power(ae, lam) * sg;

        % 等效控制
        u_eq = -power(ae, lam-1) * sg * param.B * param.c * lam * err_spd;

        % 切换控制
        u_n = -param.B * (param.L + abs(u_eq)) * sat_local(sigma, param.width);

        % ---- 控制律 ----
        u = u_eq + u_n;
        output.u = u;

        % 调试信息
        debug.sigma = sigma;
        % debug.u_eq  = u_eq;
        % debug.u_n   = u_n;
        % debug.lam   = lam;
    end

end


% 饱和边界层函数
function data = sat_local(x, width)
    if width == 0
        error('TSMC控制器：width不能为0。');
    end
    if x >= width
        data = 1;
    elseif x <= -width
        data = -1;
    else
        data = x / width;
    end
end
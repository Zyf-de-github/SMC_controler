
function [data, state] = update_filter_error(x, exp_pos, dt, filter_cfg, state)
%UPDATE_FILTER_ERROR 参考信号滤波及跟踪误差计算
%
% 输入：
%   x          当前被控对象状态
%              x.x1：位置
%              x.x2：速度
%              x.x3：加速度
%
%   exp_pos    当前时刻的原始参考位置
%   dt         仿真步长
%
%   filter_cfg 滤波器配置
%              filter_cfg.enable：是否开启滤波器
%              filter_cfg.wn：自然频率
%              filter_cfg.zeta：阻尼比
%
%   state      滤波器历史状态
%
% 输出：
%   data       当前时刻计算结果
%              data.exp_pos：原始参考位置
%              data.exp_pos_ave：滤波后参考位置
%              data.exp_spd_ave：滤波后参考速度
%              data.exp_acc_ave：滤波后参考加速度
%              data.err_pos：位置误差
%              data.err_spd：速度误差
%              data.err_acc：加速度误差
%
%   state      更新后的滤波器状态
%
% 计算逻辑迁移自原 HON.m 中的 func_fliter()

%% 输出初始化
data.exp_pos = exp_pos;

data.exp_pos_ave = state.exp_pos_ave;
data.exp_spd_ave = state.exp_spd_ave;
data.exp_acc_ave = 0;

data.err_pos = 0;
data.err_spd = 0;
data.err_acc = 0;

%% 滤波器关闭
if ~filter_cfg.enable

    % 原始参考速度估计
    exp_spd = (exp_pos - state.exp_pos_last) / dt;

    % 参考速度限幅
    exp_spd = bound_local(exp_spd, 50);

    % 计算位置误差和速度误差
    data.err_pos = x.x1 - exp_pos;
    data.err_spd = x.x2 - exp_spd;

    % 更新上一时刻参考位置
    state.exp_pos_last = exp_pos;

    % 原代码关闭滤波时，参考加速度为0
    data.exp_acc_ave = 0;

    % 保留原代码行为：关闭滤波时不更新滤波器位置和速度状态
    data.exp_pos_ave = state.exp_pos_ave;
    data.exp_spd_ave = state.exp_spd_ave;

%% 滤波器开启
else

    wn = filter_cfg.wn;
    zeta = filter_cfg.zeta;

    % 二阶滤波器
    exp_acc_ave = wn^2 * (exp_pos - state.exp_pos_ave) ...
                  - 2 * zeta * wn * state.exp_spd_ave;

    % 欧拉积分：先更新速度，再更新位置
    state.exp_spd_ave = state.exp_spd_ave + exp_acc_ave * dt;
    state.exp_pos_ave = state.exp_pos_ave + state.exp_spd_ave * dt;

    % 计算跟踪误差
    data.err_pos = x.x1 - state.exp_pos_ave;
    data.err_spd = x.x2 - state.exp_spd_ave;
    data.err_acc = x.x3 - exp_acc_ave;

    % 输出滤波结果
    data.exp_pos_ave = state.exp_pos_ave;
    data.exp_spd_ave = state.exp_spd_ave;
    data.exp_acc_ave = exp_acc_ave;

end

end


%% 局部限幅函数
function data = bound_local(x, value)

if x > value
    data = value;
elseif x < -value
    data = -value;
else
    data = x;
end

end

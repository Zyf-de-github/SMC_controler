function controller = config_controller()

    %% 当前使用的控制器

    controller.type = 'HON';

    % 可选：
    % 'HON'
    % 'ISMC'
    % 'TSMC'
    % 'PID'

    % 控制器对比开关

    controller.compare_enable = false;

    % Debug 开关
    controller.debug_enable = true;

end
"""统一验收收尾命令，按实际仿真后端选择原生接口。"""
from go1_gazebo.model import configuration


def stop_command() -> list[str]:
    # Classic 先原生暂停，再由 launch 发送关闭信号；不访问 Ignition 服务。
    cfg = configuration()
    if cfg.get('simulator') == 'classic':
        return ['gz', 'world', '-w', cfg['world'], '-p', '1']
    return ['ign', 'service', '-s', '/server_control', '--reqtype', 'ignition.msgs.ServerControl',
            '--reptype', 'ignition.msgs.Boolean', '--timeout', '3000', '--req', 'stop: true']

"""两代 Gazebo 的原生接触入口；控制回路避免额外的 Python 转发延迟。"""
from typing import Any

from gazebo_msgs.msg import ContactsState
from ros_gz_interfaces.msg import Contacts

ContactMessage = Contacts | ContactsState


def contact_source(cfg: dict[str, Any], name: str) -> tuple[type, str]:
    # Classic 控制器直接订阅原生 ROS 插件，兼容转发只供旧采集工具使用。
    return (ContactsState, 'classic/'+name) if cfg.get('simulator') == 'classic' else (Contacts, name)


def contact_pairs(message: ContactMessage) -> list[tuple[str, str]]:
    if isinstance(message, ContactsState):
        return [(c.collision1_name, c.collision2_name) for c in message.states]
    return [(c.collision1.name, c.collision2.name) for c in message.contacts]

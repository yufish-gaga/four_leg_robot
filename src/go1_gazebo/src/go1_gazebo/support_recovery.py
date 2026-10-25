"""计划支撑足短暂离地后的限速柔顺下压；不把指令压力当成真实接触。"""
import numpy as np

from go1_gazebo.kinematics import Vector


def recovery_pressures(previous: Vector, contacts: Vector, active: Vector,
                       existing: Vector, dt: float, force: float,
                       rate: float, limit: float) -> Vector:
    # 仅给实际缺接触的计划支撑脚预压，重新接触后渐出；摆腿永远不加下压力。
    available = np.maximum(0., limit-existing)
    wanted = np.minimum(force*(~np.asarray(contacts, dtype=bool))*(~active), available)
    updated = previous+np.clip(wanted-previous, -rate*dt, rate*dt)
    return np.clip(updated, 0., available)*(~active)

"""解析质量雅可比与独立中心差分交叉验证；实际控制不使用数值差分。"""
import numpy as np
import pytest

from go1_gazebo.model import configuration, official_robot
from go1_gazebo.stairs_geometry import MassModel


def test_centroid_velocity_matches_independent_mass_position_derivative() -> None:
    model=MassModel(official_robot(),list(configuration()['joints']))
    rng=np.random.default_rng(291)
    base=np.tile([.04,.8,-1.6],4)
    for _ in range(25):
        q=base+rng.uniform(-.1,.1,12);dq=rng.uniform(-2.,2.,12)
        center,velocity=model.center_state(q,dq)
        eps=1e-6
        numerical=(model.center(q+eps*dq)-model.center(q-eps*dq))/(2*eps)
        assert center==pytest.approx(model.center(q),abs=1e-12)
        assert velocity==pytest.approx(numerical,abs=1e-8)
    _,stationary=model.center_state(base,np.zeros(12))
    assert stationary==pytest.approx(np.zeros(3),abs=1e-12)

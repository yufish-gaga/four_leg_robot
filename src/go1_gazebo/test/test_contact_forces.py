"""法向力约束的物理等式、承重渐变及不可行边界；真实运动在 Gazebo 复验。"""
import numpy as np
import pytest

from go1_gazebo.contact_forces import bounded_vertical_forces
from go1_gazebo.locomotion_core import vertical_forces


def support_arms() -> np.ndarray:
    return np.array([[.2, -.1, -.29], [.2, .1, -.29], [-.2, -.1, -.29], [-.2, .1, -.29]])


def test_feasible_four_leg_loads_preserve_wrench_and_limits() -> None:
    # 从真实可行的正压力构造目标；原负力裁剪会丢失等式，约束校正必须保留。
    arms = support_arms()
    matrix = np.vstack([np.ones(4), arms[:, 1], -arms[:, 0]])
    random = np.random.default_rng(20261025)
    corrected_cases = 0
    for _ in range(100):
        expected = random.uniform(0., 110., 4)
        rhs = matrix@expected
        force, moment = np.array([0., 0., rhs[0]]), np.array([rhs[1], rhs[2], 0.])
        weights = random.uniform(.02, 1., 4)
        actual = bounded_vertical_forces(arms, force, moment, weights, 110.)
        assert np.all(actual >= 0.) and np.all(actual <= 110.)
        assert np.allclose(matrix@actual, rhs, atol=1e-8)
        old = np.clip(vertical_forces(arms, force, moment, weights), 0., 110.)
        corrected_cases += int(np.linalg.norm(matrix@old-rhs) > 1e-6)
    assert corrected_cases > 0


def test_zero_weight_touchdown_does_not_take_load() -> None:
    # 零承重的新足不能参与零空间调整，保持原三足分配与原力上限。
    arms = support_arms()
    force, moment = np.array([0., 0., 128.]), np.array([-4., 3., 0.])
    weights = np.array([1., 0., 1., 1.])
    actual = bounded_vertical_forces(arms, force, moment, weights, 110.)
    assert actual[1] == 0.
    assert np.allclose(actual, np.clip(vertical_forces(arms, force, moment, weights), 0., 110.))


def test_infeasible_force_remains_bounded() -> None:
    # 四脚上限总和小于请求时，不伪称可实现；回退原有限输出。
    actual = bounded_vertical_forces(support_arms(), np.array([0., 0., 1000.]),
        np.zeros(3), np.ones(4), 110.)
    assert np.all(np.isfinite(actual)) and np.all(actual >= 0.) and np.all(actual <= 110.)


@pytest.mark.parametrize('weights', [np.zeros(4), np.array([1., -1., 1., 1.]), np.full(4, np.nan)])
def test_invalid_load_weights_are_rejected(weights: np.ndarray) -> None:
    # 无效权重必须在控制边界明确报错，不能产生 NaN 力矩。
    with pytest.raises(ValueError, match='承重权重'):
        bounded_vertical_forces(support_arms(), np.array([0., 0., 128.]), np.zeros(3), weights, 110.)

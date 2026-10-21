"""统一规则包括优先级、稳定终点、地形相对高度和失败锁存。"""
from pathlib import Path

import pytest

from go1_gazebo.task_rules import TaskJudge
from go1_gazebo.terrain_config import height, layout, load_config


def judge(scene: str = 'flat') -> TaskJudge:
    cfg = load_config(Path(__file__).parents[1]/'config/terrain.yaml')
    return TaskJudge(layout(cfg, scene))


def sample(now: float = 0., x: float = 0., z: float = .32,
           mode: str = 'standing', **kwargs: object) -> dict:
    # 每个测试给出完整世界系样本，避免从规划状态推断成功。
    return dict(time=now, position=[x, 0., z], velocity=[0., 0., 0.], tilt=0.,
                age=0., mode=mode, contacts=[1, 1, 1, 1], motion_state='standing', **kwargs)


def hold(task: TaskJudge, start: float, end: float, x: float, z: float = .32) -> dict:
    # 连续观测才构成停稳窗口；稀疏的两个端点不能证明保持时间。
    result = task.result()
    for tick in range(round(start*10), round(end*10)+1):
        result = task.update(sample(tick/10, x, z))
    return result


@pytest.mark.parametrize('scene', ['flat', 'slope', 'stairs'])
def test_pass_requires_goal_stop(scene: str) -> None:
    task = judge(scene)
    assert task.update(sample(mode='rising'))['state'] == 'waiting'
    task.update(sample(1))
    x = task.data['finish'][0]
    goal_z = height(task.data, x)+.32
    moving = sample(2, x, goal_z)
    moving['velocity'] = [.1, 0., 0.]
    assert task.update(moving)['state'] == 'running'
    task.update(sample(3, x, goal_z))
    assert hold(task, 3.1, 10.9, x, goal_z)['state'] == 'running'
    assert task.update(sample(11, x, goal_z))['passed']
    assert task.update(sample(12, -9))['passed']


@pytest.mark.parametrize('reason,change', [
    ('fallen', {'tilt': .65}), ('fallen', {'position': [0., 0., .14]}),
    ('out_of_bounds', {'position': [0., .5, .32]}), ('timeout', {'time': 240.}),
    ('stale_feedback', {'age': .151}), ('stale_feedback', {'age': -.01}),
    ('clock_rewind', {'time': -1.}), ('invalid_feedback', {'tilt': float('nan')}),
    ('controller_protected', {'mode': 'protected'})])
def test_failures_latch(reason: str, change: dict) -> None:
    task = judge()
    task.update(sample())
    value = sample(1)
    value.update(change)
    result = task.update(value)
    assert result['state'] == 'failed' and result['reason'] == reason
    assert task.update(sample(20, 5.)) == result


def test_goal_hold_resets_on_motion_and_drift() -> None:
    task = judge()
    task.update(sample())
    task.update(sample(1, 5.))
    task.update(sample(8, 5.03))
    assert task.hold_time == 8
    assert not task.update(sample(9, 5.03))['passed']
    task.update(sample(10, 4.7))
    assert task.hold_time is None
    task.update(sample(11, 5.))
    assert hold(task, 11.1, 19, 5.)['passed']


def test_missing_samples_do_not_count_as_stable_hold() -> None:
    task = judge()
    task.update(sample())
    task.update(sample(1, 5.))
    assert not task.update(sample(9, 5.))['passed']
    assert task.hold_time == 9


@pytest.mark.parametrize('change', [{'contacts': [1, 1, 0, 1]}, {'tilt': .13},
                                     {'motion_state': 'stopping'}])
def test_goal_needs_supported_standing(change: dict) -> None:
    task = judge()
    task.update(sample())
    for tick in range(1, 100):
        value = sample(tick/10, 5.)
        value.update(change)
        assert not task.update(value)['passed']


def test_fail_before_goal_and_no_start_outside_zone() -> None:
    task = judge()
    assert task.update(sample(1, .5))['state'] == 'waiting'
    task.update(sample(2))
    assert task.update(sample(242, 5.))['reason'] == 'timeout'

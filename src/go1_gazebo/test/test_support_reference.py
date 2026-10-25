"""恢复目标须位于实测支撑区；正常摆腿与默认参考不受影响。"""
import numpy as np
import pytest

from go1_gazebo.gait import triangle_margin
from go1_gazebo.support_reference import contact_reference


def test_reference_uses_measured_supports_when_an_old_foot_is_missing() -> None:
    feet = np.array([[.2,-.1,0.],[.2,.1,0.],[-.2,-.1,0.],[-.2,.1,0.]])
    normal, shift = np.array([0.,.05]), np.zeros(2)
    planning = dict(target_margin=.02,maximum_lateral_shift=.095)
    contacts = np.array([1.,1.,1.,0.]);active=np.zeros(4,dtype=bool)
    result,recovering=contact_reference(normal,shift,np.zeros(3),feet,contacts,active,np.eye(3),planning)
    assert recovering
    assert triangle_margin(result,feet[:3,:2]) >= .02-1e-9
    assert triangle_margin(normal,feet[:3,:2]) < 0.


def test_expected_swing_does_not_freeze_the_reference() -> None:
    feet=np.array([[.2,-.1,0.],[.2,.1,0.],[-.2,-.1,0.],[-.2,.1,0.]])
    normal=np.array([0.,.02]);planning=dict(target_margin=.02,maximum_lateral_shift=.095)
    result,recovering=contact_reference(normal,np.zeros(2),np.zeros(3),feet,
        np.array([1.,1.,1.,0.]),np.array([False,False,False,True]),np.eye(3),planning)
    assert not recovering and result == pytest.approx(normal)


def test_fewer_than_three_supports_brake_instead_of_chasing_a_new_goal() -> None:
    planning=dict(target_margin=.02,maximum_lateral_shift=.095)
    current=np.array([0.,.012])
    result,recovering=contact_reference(np.array([0.,.05]),current,np.zeros(3),np.zeros((4,3)),
        np.array([1.,1.,0.,0.]),np.zeros(4,dtype=bool),np.eye(3),planning)
    assert recovering and result == pytest.approx(current)

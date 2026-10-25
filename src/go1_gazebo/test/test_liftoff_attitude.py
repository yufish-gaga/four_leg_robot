"""COM 安全但机身仍在倾转时不得起脚；恢复后须重新连续确认。"""
import numpy as np

from test_stairs import gait_fixture


def test_roll_motion_resets_confirmation_before_liftoff() -> None:
    c,state = gait_fixture()
    g,p = c.gait,c.stairs_tuning['planning']
    p['liftoff_attitude_gate'] = True
    actual=c.world_feet(state)
    # 人为准备几何可行、持续接触的三足区，独立检验姿态门控。
    g.com[:2]=np.delete(actual[:,:2],g.leg,axis=0).mean(axis=0)
    g.margin=1.;g.velocity=np.zeros(2);g.state='walking'
    g.elapsed=g.cfg['crawl']['transfer_seconds']
    g.support_stable=p['support_stable_seconds']
    g.body_roll_rate=2*p['maximum_liftoff_roll_rate']
    g.transfer(1.,.005,.02,True,actual)
    assert g.blocked and g.support_stable==0. and g.lift_count==0
    g.body_roll_rate=0.
    g.body_roll=2*p['maximum_liftoff_roll']
    g.transfer(1.005,.005,.02,True,actual)
    assert g.blocked and g.support_stable==0. and g.lift_count==0
    g.body_roll=0.
    g.transfer(1.01,p['support_stable_seconds']/2,.02,True,actual)
    assert g.blocked and g.lift_count==0
    g.transfer(1.04,p['support_stable_seconds'],.02,True,actual)
    assert g.liftoff_attitude_ready and g.stage=='swing' and g.lift_count==1

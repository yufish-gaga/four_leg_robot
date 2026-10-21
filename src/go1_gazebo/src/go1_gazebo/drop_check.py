"""自由机身落地验收：检查 IMU、接触、穿透深度与异常弹飞。"""
import argparse
import json
from pathlib import Path

import rclpy

from go1_gazebo.model import configuration
from go1_gazebo.probe import Probe, tilt


def verify(probe: Probe) -> dict[str, object]:
    test = probe.cfg['test']
    probe.require_fixture(False)
    probe.wait_ready()
    probe.spin_for(test['drop_seconds'])
    heights = [m.pose.pose.position.z for m in probe.odom_history]
    tilts = [tilt(m.pose.pose.orientation) for m in probe.odom_history]
    assert heights and probe.imu is not None, '机身状态或 IMU 数据缺失'
    contacts = {}
    for leg, messages in probe.contacts.items():
        touching = [m for m in messages if m.contacts]
        depths = [d for m in touching for c in m.contacts for d in c.depths]
        contacts[leg] = {'messages': len(messages), 'touching_messages': len(touching),
                         'reported_maximum_depth': max(depths) if depths else None,
                         'geometry_samples': len(probe.foot_surface_z[leg]),
                         'minimum_foot_surface_z': min(probe.foot_surface_z[leg], default=None),
                         'collisions': sorted({c.collision2.name for m in touching for c in m.contacts})}
    checks = {
        'imu': probe.imu_count >= test['minimum_imu_messages'],
        'four_feet': all(c['messages'] >= test['minimum_contact_messages'] and c['touching_messages'] > 0 for c in contacts.values()),
        'penetration': all(c['geometry_samples'] > 0 and c['minimum_foot_surface_z'] > -test['maximum_penetration'] for c in contacts.values()),
        'height': min(heights) > test['minimum_body_height'] and max(heights) < test['maximum_height'],
        'tilt': max(tilts) < test['maximum_tilt'],
    }
    acceleration = probe.imu.linear_acceleration
    return {'passed': all(checks.values()), 'checks': checks, 'fixture': False, 'samples': len(heights),
            'minimum_body_height': min(heights), 'maximum_body_height': max(heights),
            'maximum_tilt_radians': max(tilts), 'imu_messages': probe.imu_count,
            'imu_frame': probe.imu.header.frame_id,
            'last_acceleration': [acceleration.x, acceleration.y, acceleration.z],
            'contacts': contacts}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rclpy.init()
    probe = Probe(configuration())
    try:
        result = verify(probe)
        args.output.write_text(json.dumps(result, indent=2) + '\n')
        if not result['passed']:
            raise AssertionError(f'自由落地验收未通过：{result["checks"]}')
        probe.get_logger().info('自由机身落地、IMU 与四足接触检查通过')
    except Exception as error:
        probe.get_logger().error(str(error))
        raise
    finally:
        probe.destroy_node()
        rclpy.shutdown()

"""悬挂模式逐关节双向及近限位验收，不证明自由机身站立能力。"""
import argparse
import json
from pathlib import Path
from typing import Any

import rclpy

from go1_gazebo.audit import joint_mapping
from go1_gazebo.model import configuration, official_robot
from go1_gazebo.probe import Probe


def run_goal(probe: Probe, baseline: dict[str, float], mapping: list[dict[str, Any]],
             name: str, target_value: float, duration: float, mode: str) -> dict[str, Any]:
    # 逐次只改变一个关节，同时检查其余关节没有串线或漂移。
    test = probe.cfg['test']
    target = dict(baseline)
    target[name] = target_value
    probe.command(target, duration)
    probe.spin_for(duration + test['settle_seconds'])
    error = abs(probe.joints[name] - target_value)
    cross = max(abs(probe.joints[k] - target[k]) for k in target if k != name)
    within = all(row['lower'] <= probe.joints[row['joint']] <= row['upper'] for row in mapping)
    passed = error < test['joint_tolerance'] and cross < test['cross_joint_tolerance'] and within
    return {'joint': name, 'mode': mode, 'target': target_value,
            'actual': probe.joints[name], 'error': error,
            'other_joint_max_error': cross, 'limits_satisfied': within, 'passed': passed}


def verify(probe: Probe) -> list[dict[str, Any]]:
    cfg = probe.cfg
    test = cfg['test']
    mapping = joint_mapping(official_robot(), cfg)
    baseline = {name: settings['initial'] for name, settings in cfg['joints'].items()}
    results = []
    probe.require_fixture(True)
    probe.wait_ready()
    probe.command(baseline, test['trajectory_seconds'])
    probe.spin_for(test['trajectory_seconds'] + test['settle_seconds'])
    for joint in mapping:
        name = joint['joint']
        for sign in (1, -1):
            results.append(run_goal(probe, baseline, mapping, name,
                                    baseline[name] + sign * test['step'],
                                    test['trajectory_seconds'], f'direction_{sign:+d}'))
        for edge, sign in (('lower', 1), ('upper', -1)):
            results.append(run_goal(probe, baseline, mapping, name,
                                    joint[edge] + sign * test['limit_margin'],
                                    test['limit_trajectory_seconds'], f'near_{edge}'))
        probe.command(baseline, test['limit_trajectory_seconds'])
        probe.spin_for(test['limit_trajectory_seconds'] + test['settle_seconds'])
    return results


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rclpy.init()
    probe = Probe(configuration())
    try:
        rows = verify(probe)
        result = {'passed': all(row['passed'] for row in rows), 'fixture': True, 'checks': rows}
        args.output.write_text(json.dumps(result, indent=2) + '\n')
        if not result['passed']:
            raise AssertionError('逐关节验收未通过，请检查输出报告')
        probe.get_logger().info('12 个关节的双向及近限位检查通过')
    except Exception as error:
        probe.get_logger().error(str(error))
        raise
    finally:
        probe.destroy_node()
        rclpy.shutdown()

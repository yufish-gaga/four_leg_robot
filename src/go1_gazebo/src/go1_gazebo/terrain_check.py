"""独立球体碰撞探针检查场景；探针只有竖直约束，不给 Go1 提供支撑。"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
from typing import Any

import rclpy
from rclpy.utilities import remove_ros_args
from tf2_msgs.msg import TFMessage

from go1_gazebo.standing_check import StandingCheck


class TerrainCheck(StandingCheck):
    def __init__(self, bundle: Path) -> None:
        super().__init__()
        self.data = json.loads((bundle/'manifest.json').read_text())
        self.bundle = bundle
        self.probes: dict[str, float] = {}
        self.probe_rows: list[dict[str, Any]] = []
        self.create_subscription(TFMessage, 'terrain/probes', self.on_probes, 100)

    def on_probes(self, message: TFMessage) -> None:
        try:
            for transform in message.transforms:
                name = transform.child_frame_id.split('/')[-1]
                if name.startswith('probe_'):
                    stamp = transform.header.stamp
                    row = dict(time=stamp.sec+stamp.nanosec*1e-9, name=name,
                        x=transform.transform.translation.x, y=transform.transform.translation.y,
                        z=transform.transform.translation.z)
                    self.probes[name] = row['z']
                    if self.phase == 'terrain_measure':
                        self.probe_rows.append(row)
        except (ValueError, TypeError, AttributeError) as exc:
            self.get_logger().error(f'探针消息异常：{exc}')

    def run(self) -> dict[str, Any]:
        v = self.data['config']['validation']
        expected = self.data['probes']
        self.wait(lambda: self.latest.get('mode') == 'standing' and len(self.probes) == len(expected), v['wall_timeout'])
        self.require_free_effort_model()
        self.collect(v['settle_seconds'], 'terrain_settle')
        steady = self.metrics(self.collect(v['sample_seconds'], 'terrain_measure'))
        probes = []
        y = (self.data['config']['geometry']['width']/2+self.data['config']['robot']['half_width'])/2
        for i, point in enumerate(expected):
            rows = [r for r in self.probe_rows if r['name'] == f'probe_{i}']
            if not rows:
                raise ValueError(f'探针 {i} 无有效采样')
            values = [r['z'] for r in rows]
            error = max(abs(z-point['expected_z']) for z in values)
            spread = max(values)-min(values)
            xy_error = max(math.hypot(r['x']-point['x'], r['y']-y) for r in rows)
            probes.append(dict(index=i, **point, measured_z=values[-1], maximum_error=error,
                height_range=spread, maximum_xy_error=xy_error, samples=len(rows),
                passed=error < v['height_tolerance'] and xy_error < v['height_tolerance']
                and spread < v['maximum_height_range']))
        spawn = self.data['config']['robot']['spawn']
        positions = [r['position'] for r in self.rows if r['phase'] == 'terrain_measure']
        checks = dict(free_effort_model=True, physical_surfaces=all(p['passed'] for p in probes),
            sdf_fingerprint=hashlib.sha256((self.bundle/'world.sdf').read_bytes()).hexdigest() == self.data['sdf_sha256'],
            spawn_standing=steady['modes'] == ['standing'] and steady['four_contact_fraction'] >= v['minimum_contact_fraction']
                and steady['maximum_tilt'] < v['standing_maximum_tilt']
                and all(abs(p[2]-v['standing_height']) < v['standing_tolerance']
                        and abs(p[0]-spawn[0]) < self.data['config']['rules']['start_half_length']
                        and abs(p[1]-spawn[1]) < self.data['config']['rules']['zone_half_width'] for p in positions))
        return dict(passed=all(checks.values()), checks=checks, probes=probes,
                    standing=steady, manifest=self.data,
                    scope='terrain_collision_and_spawn_only')

    def save_probes(self, output: Path) -> None:
        if self.probe_rows:
            with (output/'probes.csv').open('w') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(self.probe_rows[0]))
                writer.writeheader()
                writer.writerows(self.probe_rows)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--bundle', type=Path, required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    if (args.bundle/'results.json').exists():
        raise ValueError('该目录已有验收结果，请生成新场景目录')
    rclpy.init()
    node = TerrainCheck(args.bundle)
    result: dict[str, Any] = dict(passed=False)
    try:
        result = node.run()
    except (ValueError, RuntimeError, TimeoutError) as exc:
        node.get_logger().error(str(exc))
        result['error'] = str(exc)
    finally:
        node.save_csv(args.bundle)
        node.save_probes(args.bundle)
        (args.bundle/'results.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
        node.get_logger().info(f'地形验收：{result.get("checks", result)}')
        node.destroy_node()
        rclpy.shutdown()
    if not result['passed']:
        raise SystemExit(1)

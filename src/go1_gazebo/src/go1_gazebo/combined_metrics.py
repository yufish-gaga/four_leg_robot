"""组合任务按地形和接缝归档实际反馈，复用坡面及台阶验收门限。"""
import json
from typing import Any

import numpy as np

from go1_gazebo.slope_metrics import motion_metrics
from go1_gazebo.stairs_check import stair_metrics
from go1_gazebo.terrain_config import height


def region_metrics(rows: list[dict[str, Any]], data: dict[str, Any]) -> dict[str, Any]:
    result = {}
    for segment in data['segments']:
        samples = [r for r in rows if r['terrain_region'] == segment['name']]
        result[segment['name']] = dict(samples=len(samples),
            maximum_tilt=max((r['tilt'] for r in samples), default=0.),
            minimum_body_clearance=min((r['position'][2]-height(data, r['position'][0]) for r in samples), default=0.),
            modes=sorted({r['route_stage'] for r in samples}),
            failures=[dict(time=r['time'], reason=r['reason']) for r in samples if r['mode'] == 'protected'])
    return result


def safe_handoff(event: dict[str, Any], index: int, route: dict[str, Any], data: dict[str, Any]) -> bool:
    # 起步和入阶继续要求静止。仅出阶允许保留楼梯低速，验收逐项核对接触、几何与姿态。
    if sum(event['contacts']) != 4 or sum(event['planned_contacts']) != 4:
        return False
    if not event.get('rolling_exit', False):
        return (event['measured_speed'] < route['stable_velocity']
                and abs(event['filtered_speed']) <= route['reference_velocity_epsilon'])
    last_step = max(segment['x1'] for segment in data['segments'] if segment['name'].startswith('step_'))
    return bool(index == 2 and event['kind'] == 'trot' and event['landing_complete']
        and event['rear_foot_x'] > last_step+route['flat_foot_margin']
        and 0. < event['filtered_speed'] <= route['stairs_velocity']
        and event['measured_speed'] <= route['exit_handoff_max_speed']
        and event['tilt'] <= route['exit_handoff_max_tilt']
        and abs(event['roll_rate']) <= route['exit_handoff_max_roll_rate'])


def assess(rows: list[dict[str, Any]], data: dict[str, Any], combined: dict[str, Any],
           stairs: dict[str, Any], slope: dict[str, Any]) -> tuple[dict[str, bool], dict[str, Any]]:
    c, st, sl = combined['test'], stairs['test'], slope['test']
    crawling = [r for r in rows if r['planner'] == 'stairs']
    ramp = [r for r in rows if r['terrain_region'] == 'ramp']
    m = stair_metrics(crawling, data)
    sm = motion_metrics(ramp, data, combined['route']['slope_velocity'], sl)
    handoffs = json.loads(rows[-1]['handoffs'])
    regions = region_metrics(rows, data)
    expected = {s['name'] for s in data['segments'] if s['name'].startswith('step_')}
    checks = dict(all_regions=all(v['samples'] >= c['minimum_region_samples'] for v in regions.values()),
        automatic_gaits=[h['kind'] for h in handoffs] == ['trot', 'crawl', 'trot'],
        safe_handoffs=len(handoffs) == 3 and all(
            safe_handoff(h, index, combined['route'], data) for index, h in enumerate(handoffs)),
        continuous_handoffs=len(handoffs) == 3 and all(h['foot_reference_jump'] <= c['transition_maximum_foot_jump']
            and h['body_reference_jump'] <= c['transition_maximum_body_jump'] for h in handoffs),
        no_reset={r['activation_count'] for r in rows} == {1} and len({r['activation_stamp'] for r in rows}) == 1,
        auto_stop=rows[-1]['route_stage'] == 'finished' and rows[-1]['command'] > 0 and rows[-1]['effective_command'] == 0,
        confirmed_landings=m['lifts'] == m['touchdowns'] and m['lifts'] > 0,
        all_treads=all(set(v) == expected for v in m['tread_visits']),
        stair_support=m['minimum_lift_margin'] >= st['minimum_lift_margin'] and m['minimum_swing_margin'] >= st['minimum_swing_margin'],
        footholds=m['minimum_edge_clearance'] >= st['minimum_edge_clearance'] and m['maximum_landing_error'] <= st['maximum_landing_error'],
        riser_clearance=m['minimum_riser_clearance'] >= st['minimum_riser_clearance'],
        slope_tracking=sm['maximum_pitch_error'] < sl['maximum_pitch_error'] and sm['speed_rmse'] < sl['maximum_speed_rmse'],
        slope_support=sm['slip']['windows'] > 0 and sm['slip']['maximum'] < sl['maximum_stance_slip']
            and sm['slip']['p95'] < sl['maximum_p95_stance_slip'],
        collision_free=max(r['collision_count'] for r in rows) == 0,
        posture=max(r['tilt'] for r in rows) < st['maximum_tilt'] and max(abs(r['angles'][0]) for r in rows) < st['maximum_roll'],
        body_height=max(abs(r['position'][2]-r['height_reference']) for r in rows) < st['maximum_height_error']
            and min(v['minimum_body_clearance'] for v in regions.values()) > st['minimum_body_clearance'],
        route=max(abs(r['position'][1]) for r in rows) < st['maximum_lateral_error'],
        continuous_feedback=max(np.diff([r['time'] for r in rows])) < c['maximum_sample_gap'])
    return {k: bool(v) for k, v in checks.items()}, dict(stairs=m, slope=sm, regions=regions, handoffs=handoffs,
        route_events=json.loads(rows[-1]['route_events']), seconds=rows[-1]['time']-rows[0]['time'])

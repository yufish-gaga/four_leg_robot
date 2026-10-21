"""地形真实变换、接缝和配置边界的独立计算回归。"""
import copy
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml

from go1_gazebo.terrain import generate, save_bundle
from go1_gazebo.terrain_config import height, layout, load_config


def config() -> dict:
    return load_config(Path(__file__).parents[1]/'config/terrain.yaml')


@pytest.mark.parametrize('scene', ['flat', 'slope', 'stairs', 'combined'])
def test_collision_top_and_seams(scene: str) -> None:
    cfg = config()
    sdf, data = generate(cfg, scene, True)
    root = ET.fromstring(sdf)
    # 独立从 SDF 盒体姿态与尺寸重建上表面两个端点。
    for segment in data['segments']:
        model = root.find(f'world/model[@name="terrain_{segment["name"]}"]')
        pose = list(map(float, model.findtext('pose').split()))
        size = list(map(float, model.findtext('link/collision/geometry/box/size').split()))
        angle = pose[4]
        endpoints = []
        for sign in (-1, 1):
            x = pose[0]+sign*size[0]/2*math.cos(angle)+size[2]/2*math.sin(angle)
            z = pose[2]-sign*size[0]/2*math.sin(angle)+size[2]/2*math.cos(angle)
            endpoints.append((x, z))
        assert endpoints[0] == pytest.approx((segment['x0'], segment['z0']))
        assert endpoints[1] == pytest.approx((segment['x1'], segment['z1']))
        assert size[1] == cfg['geometry']['width']
        assert model.findtext('link/collision/surface/friction/ode/mu') == str(cfg['geometry']['friction'])
        assert ET.tostring(model.find('link/collision/geometry')) == ET.tostring(model.find('link/visual/geometry'))
    for left, right in zip(data['segments'], data['segments'][1:]):
        assert left['x1'] == pytest.approx(right['x0'])
        assert 0 <= right['z0']-left['z1'] <= cfg['geometry']['step_height']+1e-12
    assert generate(cfg, scene, True)[0] == sdf


def test_slope_length_and_tread_margin() -> None:
    cfg = config()
    ramp = layout(cfg, 'slope')['segments'][1]
    assert math.hypot(ramp['x1']-ramp['x0'], ramp['z1']) == pytest.approx(2.)
    # 验证生成坡面遵循当前配置，不把旧的 5 度默认值固化在断言里。
    assert math.degrees(math.atan2(ramp['z1'], ramp['x1']-ramp['x0'])) == pytest.approx(cfg['geometry']['slope_angle_deg'])
    stairs = layout(cfg, 'stairs')
    assert height(stairs, 1.) == .03
    assert height(stairs, 1.7) == .09
    assert stairs['usable_tread'] == pytest.approx(.18)
    with pytest.raises(ValueError):
        height(stairs, -2.)


@pytest.mark.parametrize('section,key,value', [
    ('geometry', 'slope_angle_deg', float('nan')), ('geometry', 'slope_angle_deg', 90),
    ('geometry', 'step_count', 2.5), ('geometry', 'step_count', True),
    ('geometry', 'tread_depth', .10), ('geometry', 'width', .3),
    ('geometry', 'platform_length', .5), ('geometry', 'friction', -1),
    ('robot', 'spawn', [1., 0., .38]), ('robot', 'spawn', [0., .5, .38]),
    ('robot', 'spawn', [0., 0., -.1]), ('robot', 'spawn', [0., 0.])])
def test_invalid_parameters(tmp_path: Path, section: str, key: str, value: object) -> None:
    cfg = config()
    cfg[section][key] = value
    path = tmp_path/'bad.yaml'
    path.write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError):
        layout(load_config(path), 'slope')


def test_frozen_bundle_and_parameter_effect(tmp_path: Path) -> None:
    cfg = config()
    first = save_bundle(cfg, 'stairs', tmp_path)
    changed = copy.deepcopy(cfg)
    changed['geometry'].update(step_height=.05, tread_depth=.4, width=1.5, friction=.4)
    sdf, second = generate(changed, 'stairs')
    assert second['sdf_sha256'] != first['sdf_sha256']
    assert height(second, 1.9) == pytest.approx(.15)
    assert '0.4</mu>' in sdf
    (tmp_path/'results.json').write_text('{}')
    with pytest.raises(ValueError):
        save_bundle(cfg, 'stairs', tmp_path)

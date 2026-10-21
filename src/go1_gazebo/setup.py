from glob import glob

from setuptools import find_packages, setup

# 保持标准 ament_python 包结构，业务源码统一放在 src 下。
setup(
    name='go1_gazebo', version='0.1.0', packages=find_packages('src'),
    package_dir={'': 'src'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/go1_gazebo']),
        ('share/go1_gazebo', ['package.xml']),
        ('share/go1_gazebo/launch', glob('launch/*.launch.py')),
        ('share/go1_gazebo/config', glob('config/*.yaml') + glob('config/*.config')),
        ('share/go1_gazebo/urdf', glob('urdf/*.sdf')),
    ],
    install_requires=['setuptools'], tests_require=['pytest'], zip_safe=True,
    maintainer='Go1 simulation maintainers', maintainer_email='maintainer@example.org',
    description='Go1 Gazebo Classic 11 integration', license='BSD-3-Clause',
    entry_points={'console_scripts': [
        # Classic 真实传感器与连杆真值接入现有控制话题。
        'classic_bridge = go1_gazebo.classic_bridge:main',
        'check_model = go1_gazebo.audit:main',
        'check_drives = go1_gazebo.drive_check:main',
        'check_drop = go1_gazebo.drop_check:main',
        # 阶段 3 复用同一个悬挂场景，新增足端轨迹验收入口。
        'check_foot_trajectory = go1_gazebo.trajectory_check:main',
        # 站立控制与独立验收分离，力矩 PD 仅由前者执行。
        'standing = go1_gazebo.standing_node:main',
        'check_standing = go1_gazebo.standing_check:main',
        # 行走共用原生 PD，独立入口避免同时运行两套目标生成器。
        'locomotion = go1_gazebo.locomotion_node:main',
        'check_locomotion = go1_gazebo.locomotion_check:main',
        # 地形生成、碰撞验收和任务记录独立于控制器。
        'generate_terrain = go1_gazebo.terrain:main',
        'check_terrain = go1_gazebo.terrain_check:main',
        'terrain_task = go1_gazebo.task_node:main',
        'terrain_task_drive = go1_gazebo.task_drive:main',
        # 斜坡保持独立入口，平地回归继续使用原 locomotion。
        'slope_locomotion = go1_gazebo.slope_node:main',
        'check_slope = go1_gazebo.slope_check:main',
        # 台阶独立控制和验收，沿用共同保护链。
        'stairs_locomotion = go1_gazebo.stairs_node:main',
        'check_stairs = go1_gazebo.stairs_check:main',
        # 组合路线只有一个目标生成器，自动完成步态交接。
        'combined_locomotion = go1_gazebo.combined_node:main',
        'check_combined = go1_gazebo.combined_check:main',
        'fetch_meshes = go1_gazebo.fetch_meshes:main',
    ]},
)

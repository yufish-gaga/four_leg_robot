"""启动时展示已冻结的实际参数，便于核对本次运行使用的版本。"""
from pathlib import Path
import json
import os
import sys

import yaml


def show_stability(planning: dict, configs: dict) -> None:
    # 把当前试验的稳定性条件明确打印出来，不能只凭启动成功判断采用版。
    print(f'全身重心速度反馈={planning.get("centroid_feedback",False)}；'
          f'起脚姿态确认={planning.get("liftoff_attitude_gate",False)}',flush=True)
    if planning.get('liftoff_attitude_gate',False):
        print(f'起脚横滚上限={planning["maximum_liftoff_roll"]} rad；'
              f'角速度上限={planning["maximum_liftoff_roll_rate"]} rad/s',flush=True)
    print(f'支撑安全余量={planning["support_margin"]} m；目标余量={planning["target_margin"]} m；'
          f'速度预测时间={planning["balance_horizon"]} s',flush=True)
    quality=configs.get('motion_quality',{}).get('combined',{})
    if quality.get('enabled',False):
        print(f'独立侧摆筛选：最大横滚≤{quality["maximum_roll_degrees"]}°；'
              f'最大横向跟踪误差≤{quality["maximum_lateral_tracking_error"]} m',flush=True)


def show(scene: str, folder: Path) -> None:
    configs={p.stem:yaml.safe_load(p.read_text()) for p in folder.glob('*.yaml')}
    motor=configs['walking_controllers']['/**/joint_effort_controller']['ros__parameters']
    print(f'本次配置：{scene}；关节 kd={motor["kd"]}',flush=True)
    # 输出实际运行环境，软件渲染资源约束也属于复现条件。
    print(f'llvmpipe 渲染线程上限 LP_NUM_THREADS={os.environ.get("LP_NUM_THREADS","驱动默认")}',flush=True)
    if scene in ('flat','slope'):
        # 展示实际场景覆盖值，避免只看到基础 YAML 而误判本次速度和步频。
        walking=dict(configs['locomotion'])
        if scene=='slope':
            walking.update(configs['slope']['walking_overrides'])
        print(f'最大速度={walking["maximum_velocity"]} m/s；加速度={walking["acceleration"]} m/s²；'
              f'对角周期={walking["trot"]["period"]} s；支撑占比={walking["trot"]["duty_factor"]}',flush=True)
    if scene in ('stairs','combined'):
        profile='combined_stairs' if scene=='combined' and 'combined_stairs' in configs else 'stairs'
        stairs=configs[profile];walking=stairs['walking_overrides'];crawl=walking['crawl']
        print(f'楼梯档位：{profile}.yaml',flush=True)
        damping=walking.get('body_kd',configs['locomotion']['body_kd'])
        print(f'爬楼指令速度={stairs["test"]["velocity"]} m/s；'
              f'加速度={walking["acceleration"]} m/s²；机身阻尼={damping}',flush=True)
        print(f'单腿节拍={crawl["step_seconds"]} s；转移={crawl["transfer_seconds"]} s；'
              f'摆腿={crawl["swing_seconds"]} s',flush=True)
        # 显示实际开启的连续轨迹参数，运行时可以核对采用版本。
        planning=stairs['planning']
        show_stability(planning,configs)
        print(f'连续机身预览={planning.get("continuous_surface_preview",False)}；重心使用原限速与限加速度滤波',flush=True)
        print(f'连续落脚参考交接={planning.get("continuous_landing_handoff",False)}；下一腿仍需连续四足确认',flush=True)
        # 把接触恢复参考与实际恢复压力分别显示，便于核对每次运行版本。
        print(f'按实测有效支撑区恢复重心={planning.get("contact_aware_reference",False)}',flush=True)
        print(f'连续支撑目标预览={planning.get("continuous_support_preview",False)}；'
              f'四足确认={planning["landing_stable_seconds"]} s；落脚交接={planning["landing_blend_seconds"]} s',flush=True)
        print(f'缺接触支撑足恢复力上限={planning.get("support_recovery_force",0.)} N；'
              f'变化率={planning.get("support_recovery_rate",0.)} N/s；仅实测离地的计划支撑脚生效',flush=True)
        # 同时显示算法开关，避免只凭速度误判正在使用的控制版本。
        print(f'四足法向力约束校正={stairs["planning"].get("constrained_force_allocation",False)}',flush=True)
        # 显示当前补偿档位，运行者可以核对本次是否使用稳定性修复。
        print(f'支撑足竖直补偿增益={stairs["planning"].get("stance_height_feedback",0.)}；'
              f'补偿上限={stairs["planning"].get("stance_height_limit",0.)} m',flush=True)
        if stairs['planning'].get('stance_height_feedback',0.) > 0.:
            print('补偿方式：仅姿态引起的向上收脚；保留机身高度反馈（ST04）',flush=True)
    if scene=='combined':
        route=configs['combined']['route']
        print(f'组合限速：平地={route["flat_velocity"]}，坡面={route["slope_velocity"]}，'
              f'楼梯={route["stairs_velocity"]} m/s',flush=True)
        print(f'验收启动请求={configs["combined"]["test"]["velocity"]} m/s；'
              f'旧停车后收比例={route.get("entry_stop_retraction_scale",1.0)}（关闭正向停车时使用）',flush=True)
        print(f'入阶正向停车={route.get("entry_forward_stop",False)}；'
              f'首阶前爬行速度上限={route.get("entry_crawl_velocity",route["stairs_velocity"])} m/s',flush=True)
    print(f'完整参数快照：{folder.resolve()}',flush=True)


if __name__=='__main__':
    if len(sys.argv)>3:
        environment={key:os.environ.get(key) for key in ('ROS_DOMAIN_ID','RMW_IMPLEMENTATION',
            'ROS_LOCALHOST_ONLY','LP_NUM_THREADS','OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','GAZEBO_MASTER_URI')}
        Path(sys.argv[3]).write_text(json.dumps(environment,ensure_ascii=False,indent=2)+'\n')
    show(sys.argv[1],Path(sys.argv[2]))

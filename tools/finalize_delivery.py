"""所有重复测试结束且完整审计通过后，生成报告、计划状态和可校验交付包。"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time
from typing import Any

from delivery_support import hashes, living, write_json


def validate(root: Path, summary: dict[str, Any]) -> dict[str, Any]:
    # 不以程序退出码或少数成功样本代替完整分母、独立审计和依赖一致性。
    assert summary['passed'] and summary['complete'] and summary['audit_complete'], '完整重复验收未通过'
    assert all(c['expected'] == 20 and c['completed'] == 20 and c['success_rate'] >= .9 for c in summary['fixed'].values())
    assert len(summary['fixed']) == 8 and all(c['completed'] == 3 for c in summary['sweeps'].values())
    assert hashes(Path('src')) == json.loads((root/'frozen/source_sha256.json').read_text())
    assert '158 tests, 0 errors, 0 failures, 0 skipped' in (root.parent/'clean_test_result.log').read_text()
    assert '4 passed' in (root.parent/'tools_tests_final.log').read_text()
    clean = json.loads((root.parent/'clean_reproduction_summary.json').read_text())
    assert clean['passed'] and clean['controller_clean_exit']
    assert json.loads((root.parent/'configuration_boundaries.json').read_text())['passed']
    dependencies = subprocess.check_output(['dpkg-query', '-W', '-f=${Package}\t${Version}\n'], text=True)
    assert dependencies == (root/'frozen/dependencies.tsv').read_text(), '测试期间系统依赖发生变化'
    tracked = {}
    for path in root.glob('*/*/*/execution.json'):
        row = json.loads(path.read_text())
        tracked.update({int(k): v for k, v in row['tracked_pids'].items()})
        assert not row['remaining_pids'], str(path)
    alive = [p.pid for p in living(tracked)]
    assert not alive, f'正式场景仍有运行进程：{alive}'
    write_json(root.parent/'cleanup_final.json', dict(passed=True, checked_pids=len(tracked), alive_pids=alive))
    return clean


def tables(summary: dict[str, Any]) -> tuple[str, str, str]:
    labels = dict(flat='平地五米及完整启停', slope5='5° / 2 m 坡面', slope10='10° / 2 m 坡面',
        stairs1='1 级台阶', stairs3='3 级台阶', stairs5='5 级台阶', combined5='5° 组合路线', combined10='10° 组合路线')
    fixed, sweeps, failures = [], [], []
    for name, c in summary['fixed'].items():
        s = c['statistics_successes_only']
        ci = c['wilson_95']
        fixed.append(f'| {labels[name]} | {c["successes"]}/20 | {100*c["success_rate"]:.0f}% | '
            f'{100*ci[0]:.1f}～{100*ci[1]:.1f}% | {s["completion_seconds"]["mean"]:.2f} | '
            f'{s["speed_reference_rmse"]["maximum"]:.4f} | {s["maximum_tilt"]["maximum"]:.4f} |')
    for name, c in summary['sweeps'].items():
        sweeps.append(f'| {name} | {c["successes"]}/3 | {"全部通过" if c["successes"] == 3 else "存在失败，见原始记录"} |')
    for group in ('fixed', 'sweeps'):
        for name, c in summary[group].items():
            for r in c['failures']:
                reason = r.get('error') or ', '.join(r['failed_checks']) or r.get('metrics_error') or '独立审计未通过'
                artifact = 'results.json'
                if r.get('independent_audit') and not r['independent_audit']['passed']:
                    reason = '独立审计失败：'+', '.join(k for k, v in r['independent_audit'].get('checks', {}).items() if not v)
                    artifact = 'csv_audit.json'
                failures.append(f'- [{group}/{name}/{r["trial"]:02d}](logs/stage10/acceptance/{r["path"]}/{artifact})：{reason}；[启动日志](logs/stage10/acceptance/{r["path"]}/launch.log)。')
    return '\n'.join(fixed), '\n'.join(sweeps), '\n'.join(failures) or '最终冻结矩阵未出现失败；探索期真实失败另列，不能因此宣称没有能力边界。'


def report_results(summary: dict[str, Any]) -> str:
    fixed, sweeps, failures = tables(summary)
    total = sum(c['successes'] for c in summary['fixed'].values())
    sweep = sum(c['successes'] for c in summary['sweeps'].values())
    return f'''# 阶段 10：重复验证与项目交付

**阶段十已完成。** 2026-10-20（Asia/Shanghai），八组固定条件各完成 20 次独立真实仿真，共 {total}/160 通过；各组均达到经验成功率至少 90% 的冻结目标。11 组参数变化共 {sweep}/33 通过，结果与限制单列。完整分母与原始证据见 [汇总](logs/stage10/acceptance/suite_summary.json)、[统计 CSV](logs/stage10/acceptance/statistics.csv) 和 [独立审计](logs/stage10/acceptance/independent_audit.json)。

## 冻结条件与统计方法

Ubuntu 22.04、ROS 2 Humble、Gazebo Fortress、固定版本官方 Go1，自由机身、重力、真实足端/地形碰撞、自碰撞和原生 1 kHz 受限力矩 PD。官方模型、网格、实际执行 Python、原生动态库、源码、参数、SHA-256 和本机完整 deb 版本清单保存在 [冻结目录](logs/stage10/acceptance/frozen/)。物理步长 1 ms、目标实时率 1.0、摩擦 0.6，最多两个独立通信域/分区的单机器人实例并发；数值库线程固定为 1。

矩阵在 `src/go1_gazebo/config/delivery.yaml`。每组试验号预定为 01～20，每次重新启动物理仿真；任务中不复位、搬动或人工调参。相同冻结版本的前期三次单阶与三次组合复核复用原记录，不重跑取优。失败、异常退出、超时与缺失不移出分母；成功还须通过 CSV/SDF/指纹及正常收尾复核。20 次经验比例不等于总体成功率保证，Wilson 95% 区间明确显示小样本不确定性。

## 固定条件结果

台阶均为阶高 3 cm、踏面 30 cm；坡面长度固定为沿坡 2 m，宽 1.2 m。组合路线为平地 → 坡面 → 中间平台 → 三级台阶 → 终点平台，自动切换并连续四足停稳 8 s。

| 条件 | 成功次数 | 样本成功率 | Wilson 95% 区间 | 平均完成时间 s | 最差速度参考 RMSE m/s | 最差最大倾斜 rad |
| --- | --- | --- | --- | --- | --- | --- |
{fixed}

完成时间：坡面/台阶/组合从统一任务开始计时到终点通过；平地为完整爬行、五米对角步态、三次停止、再启动与指令超时协议的记录窗口。速度误差相对过滤后的纵向速度参考，含启停；与阶段七“相对恒定指令”的 RMSE 定义分开。表中时间和误差统计仅使用成功运行，失败的运行时长、轨迹、姿态和首因另外保留。汇总同时给出横滚/俯仰标准差、俯仰跟踪 RMSE、最差反馈年龄与采样间隔。

![固定条件成功次数、时间、速度与姿态](stage10_statistics.png)

## 参数变化与可用范围

按同一冻结代码，每个变化点独立运行三次：平地速度 0.08/0.12 m/s（基线 0.10），5° 坡面速度 0.04/0.08 m/s（基线 0.06），坡度 7.5°，台阶阶高 2 cm、速度 0.015/0.022 m/s（基线 0.018），组合出生位置 (-0.08,0.05)/(0.08,-0.05) m，以及 10° 坡面接 2 cm 台阶。几何其余尺寸与验收门限保持一致。

| 变化点（配置键） | 成功次数 | 结论 |
| --- | --- | --- |
{sweeps}

'''


def report_delivery(summary: dict[str, Any], clean: dict[str, Any]) -> str:
    # 模板分段保持函数长度约束，动态统计只来自已经验收的汇总。
    _, _, failures = tables(summary)
    return f'''这些是测试点，不代表任意中间值或多参数任意组合都已经验收。三次扫查不替代固定条件的 20 次统计。12° 坡面、4 cm 阶高及六级台阶由当前配置范围检查拒绝，见 [边界记录](logs/stage10/configuration_boundaries.json)；这是配置保护边界，不是实测物理极限。

## 失败记录与稳定性修正

最终冻结矩阵：

{failures}

探索目录 `diagnostic_parallel`、`diagnostic_serial`、`diagnostic_projection`、`diagnostic_balance` 保留旧版本的 `support_contact_loss`、`kick_or_early_contact`、`com_transfer_timeout` 及中断记录，不混入最终版本的统计。早期四路负载下出现问题；串行首轮通过，但后续部分对照与其他探索重叠，因此不能把唯一根因归于并发。

重心支撑目标改为按有向边距直接求线段约束交集，替换原每周期 24 次二分；随机旋转、腿序、位置与原算法一致性测试通过。此优化后仍观察到接触问题，因此没有仅凭耗时优化宣布修复。抬腿现要求实际支撑接触、当前 COM 及基于机身平移速度的 0.15 s 外推余量均满足 15 mm，并持续 0.05 s；目标余量为 35 mm。新摆腿重新开始连续支撑丢失窗口。外推不是包含所有关节运动的精确 COM 速度估计。更严格参数出现过转移超时，原始结果保留。

原测试门限、力矩上限、碰撞/提前触地/踏空保护、任务时限及终点 8 s 条件未放宽。修改集中于 `stairs_geometry.py`、`stairs_gait.py`、`stairs_core.py`、`stairs.yaml` 和对应测试；新增交付矩阵及 `tools/` 批量、审计、统计、绘图、打包工具。另更新 README、plan.md、.gitignore、本报告和交付数据。

冻结版本观察到少量 SIGINT 收尾期的 rclpy 订阅转换 `RuntimeError: Unable to convert call argument to Python object`，导致控制节点退出码 1；发生前运动及终点检查已经完成。完整验收将这些运行计为失败，原始堆栈与独立审计保留。这轮保持同一冻结代码统计，没有在途中修改退出逻辑；堆栈和时序可用于后续定位，尚未证明唯一根因。前期即时进度中的“运动检查通过”不能代替包含正常退出的整次成功率。

## 复现、图表与交付件

见 [README](../README.md) 的干净系统 Python 环境与阶段十命令。单次完整路线入口仍为 `ros2 launch go1_gazebo combined_check.launch.py output_dir:=新的目录`；独立场景入口为 `locomotion_check` / `slope_check` / `stairs_check.launch.py`。批量使用 `python3 tools/run_delivery.py --output 新的目录 --group fixed`，再执行 `--group sweeps`；不要覆盖已有记录。

[干净构建](logs/stage10/clean_build.log) 三包通过，无警告；[158 条 colcon 记录](logs/stage10/clean_test_result.log) 零错误/失败/跳过，[四项交付工具测试](logs/stage10/tools_tests_final.log) 通过。冻结源码在全新工作空间重新构建、启动完整组合任务并通过全部 23 项检查，见 [独立复现](logs/stage10/clean_reproduction_summary.json)。最终组合场景采样 448 条原生实时率，中位数 {clean['real_time']['median']:.4f}，范围 {clean['real_time']['minimum']:.4f}～{clean['real_time']['maximum']:.4f}，采样约 44.924 s；仅代表本机无图形条件。所有正式场景的已记录进程已退出，见 [清理审计](logs/stage10/cleanup_final.json)。

![实际足端、机身、姿态、速度及重心曲线](stage10_tracking.png)

速度图同时显示实际纵向速度与过滤后的控制参考，包含爬阶重心转移的速度波动。COM 图展示候选三角形余量，四足接触转移期间可能为负；该正式示例的所有负值样本均有四足接触，摆腿期另按实际支撑门限验收，见 [图表复核](stage10_plot_review.json)。

[遥测重绘视频](stage10_telemetry_replay.mp4) 由正式 5° 组合第 1 次的真实关节、机身和足端遥测驱动，四倍速，约 51 s，明确标注 TELEMETRY REPLAY。它是三维重建分析材料；真实 Gazebo GUI 录像与模型显示补充验收见 [图形修复记录](gazebo_visual_fix.md)。每帧恢复的足端与原始实际 FK/里程计足端一致性有断言检查。原始 CSV 保留，第二次起为无损 gzip。

交付压缩包位于工程 `delivery/`：源码与官方网格包 `go1_stage10_source.tar.gz`、全阶段原始证据包 `go1_stage10_evidence.tar.gz`、`manifest.json` 与 `SHA256SUMS`。在包所在目录运行 `sha256sum -c SHA256SUMS`，两个包解到同一目录，进入 `go1_stage10` 后按 README 构建。依赖版本清单随证据交付，压缩包不含系统 ROS/Gazebo 安装。

## 真值与已知限制

控制使用冻结的已知地形剖面、仿真机身位置/速度、IMU、关节及接触事件。COM、实际足端与支撑期位移来自模型、FK 和里程计估计，包含柔顺与时间同步误差，不解释为独立光学测量、实测足力或纯摩擦滑移。Fortress 接触力/深度字段的限制沿用阶段二说明。

结论仅覆盖已记录版本、正向直线、已知上坡/上台阶和上述测试点。没有未知地形感知、转弯、下坡/下阶、坡中或阶中恢复、GUI 或实机验收；不能将本次仿真成功率外推为真实机器人安全保证。
'''


def finalize(root: Path) -> None:
    summary = json.loads((root/'suite_summary.json').read_text())
    clean = validate(root, summary)
    subprocess.run([sys.executable, 'tools/plot_delivery.py', str(root), '--run',
        str(root/'fixed/combined5/01'), '--output', 'docs'], check=True)
    report_path, plan_path = Path('docs/stage10_report.md'), Path('plan.md')
    old_report, old_plan = report_path.read_text(), plan_path.read_text()
    start, end = old_plan.index('### 阶段 10'), old_plan.index('## 建议验收指标')
    section = old_plan[start:end].replace('- [ ]', '- [x]')
    # 图表复核后重新交付时，完成说明仅保留一份。
    if '2026-10-20 阶段十完成：' not in section:
        section = section.replace('**目标：** 确认结果稳定、能力边界清楚且可以复现。',
            '**目标：** 确认结果稳定、能力边界清楚且可以复现。\n\n2026-10-20 阶段十完成：八组各20次固定条件均达到冻结经验成功率目标；33次参数扫查、独立数据审计、干净构建完整复现、曲线、遥测视频及可校验交付包已整理。详见 [阶段十报告](docs/stage10_report.md)。')
    try:
        report_path.write_text(report_results(summary)+report_delivery(summary, clean))
        plan_path.write_text(old_plan[:start]+section+old_plan[end:])
        subprocess.run([sys.executable, 'tools/package_delivery.py'], check=True)
        subprocess.run(['sha256sum', '-c', 'SHA256SUMS'], cwd='delivery', check=True)
    except (OSError, subprocess.CalledProcessError):
        # 打包失败恢复完成标记，保留已有压缩输出供诊断，不伪称项目已经交付。
        report_path.write_text(old_report)
        plan_path.write_text(old_plan)
        raise
    write_json(root.parent/'finalization.json', dict(passed=True, fixed_successes=sum(c['successes'] for c in summary['fixed'].values()),
        fixed_trials=160, sweep_successes=sum(c['successes'] for c in summary['sweeps'].values()), sweep_trials=33,
        report=str(report_path), packages=json.loads(Path('delivery/manifest.json').read_text())))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--wait', action='store_true')
    args = parser.parse_args()
    if args.wait:
        while not (args.root.parent/'summary_final.log').exists() or not (args.root.parent/'summary_final.log').stat().st_size:
            time.sleep(30.)
    finalize(args.root)


if __name__ == '__main__':
    main()

"""只采集 Gazebo GUI 实际窗口，画面来自真实物理仿真与官方网格。"""
import argparse
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import time
from typing import Any

from ament_index_python.packages import get_package_share_directory
import yaml

from delivery_support import children, living, stop, write_json
from go1_gazebo.model import configuration


def service(env: dict[str, str], cfg: dict[str, Any], name: str, kind: str, request: str) -> None:
    if cfg.get('simulator') == 'classic':
        # Classic 用原生世界命令暂停，不能调用 Fortress 的 /world 服务。
        subprocess.run(['gz', 'world', '-w', cfg['world'], '-p', str(int('true' in request))],
            env=env, check=True, timeout=cfg['startup_timeout'])
        return
    # 所有画面由 Gazebo 原生渲染器生成，此处只控制其相机、录制和暂停服务。
    result = subprocess.run(['ign', 'service', '-s', name, '--reqtype', 'ignition.msgs.'+kind,
        '--reptype', 'ignition.msgs.Boolean', '--timeout', str(cfg['service_timeout_ms']),
        '--req', request], env=env, capture_output=True, text=True, timeout=cfg['startup_timeout'])
    if result.returncode or 'data: true' not in result.stdout:
        raise RuntimeError(f'Gazebo 服务失败 {name}: {result.stdout} {result.stderr}')


def window(env: dict[str, str], process: subprocess.Popen, tracked: dict[int, float]) -> tuple[str, int, int] | None:
    # 用所属进程筛选窗口，录屏范围不包含用户桌面和其他应用。
    children(process, tracked)
    tree = subprocess.check_output(['xwininfo', '-root', '-tree'], env=env, text=True)
    for line in tree.splitlines():
        match = re.search(r'(0x[0-9a-f]+) "Gazebo":.*?\s(\d+)x(\d+)\+', line)
        if match:
            info = subprocess.check_output(['xprop', '-id', match[1], '_NET_WM_PID'], env=env, text=True)
            if info.strip().split()[-1].isdigit() and int(info.strip().split()[-1]) in tracked:
                return match[1], int(match[2]), int(match[3])
    return None


def wait_gui(env: dict[str, str], cfg: dict[str, Any], process: subprocess.Popen,
             tracked: dict[int, float]) -> tuple[str, int, int]:
    deadline = time.monotonic()+cfg['startup_timeout']
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError('Gazebo 启动提前结束，请检查 launch.log')
        try:
            if cfg.get('simulator') == 'classic':
                target = window(env, process, tracked)
                if target is not None:
                    return target
                time.sleep(cfg['poll_seconds'])
                continue
            result = subprocess.run(['ign', 'service', '-i', '-s', '/gui/follow'], env=env,
                capture_output=True, text=True, timeout=cfg['service_probe_timeout'])
            target = window(env, process, tracked)
            if 'ignition.msgs.StringMsg' in result.stdout and target is not None:
                return target
        except subprocess.TimeoutExpired:
            print('等待 Gazebo 图形窗口与相机服务……', flush=True)
        time.sleep(cfg['poll_seconds'])
    raise TimeoutError('Gazebo GUI 窗口或相机未就绪')


def follow(env: dict[str, str], cfg: dict[str, Any]) -> None:
    if cfg.get('simulator') == 'classic':
        # Classic 相机在世界 SDF 的 track_visual 中绑定，避免 CLI 等待不存在的相机订阅。
        return
    x, y, z = cfg['follow_offset']
    service(env, cfg, '/gui/follow', 'StringMsg', 'data: '+json.dumps(cfg['target']))
    service(env, cfg, '/gui/follow/offset', 'Vector3d', f'x: {x}, y: {y}, z: {z}')


def capture(output: Path, cfg: dict[str, Any], env: dict[str, str], process: subprocess.Popen,
            tracked: dict[int, float]) -> dict[str, Any]:
    target, width, height = wait_gui(env, cfg, process, tracked)
    follow(env, cfg)
    video = output/'gazebo.mp4'
    command = ['ffmpeg', '-hide_banner', '-loglevel', 'warning', '-f', 'x11grab', '-window_id', target,
        '-video_size', f'{width}x{height}', '-framerate', str(cfg['frame_rate']), '-i', env['DISPLAY'],
        '-vf', 'pad=ceil(iw/2)*2:ceil(ih/2)*2', '-c:v', 'libx264', '-preset', 'ultrafast',
        '-crf', str(cfg['video_crf']), '-threads', str(cfg['encoder_threads']), '-pix_fmt', 'yuv420p', str(video)]
    with (output/'capture.log').open('w') as log:
        recorder = subprocess.Popen(command, env=env, stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT)
        try:
            print('只录制 Gazebo 窗口；继续真实物理仿真。', flush=True)
            service(env, cfg, '/world/'+cfg['world']+'/control', 'WorldControl', 'pause: false')
            bound = False
            deadline = time.monotonic()+cfg['task_timeout']
            while not (output/'results.json').exists():
                children(process, tracked)
                if process.poll() is not None or recorder.poll() is not None or time.monotonic() >= deadline:
                    raise TimeoutError('真实仿真或窗口录屏未正常完成，请检查日志')
                # 起立完成证明模型已生成，再绑定相机，避免渲染节点尚不存在时丢失跟随。
                if not bound and 'standing:' in (output/'launch.log').read_text():
                    follow(env, cfg)
                    bound = True
                time.sleep(cfg['poll_seconds'])
            assert bound, 'Go1 相机跟随未完成绑定'
            service(env, cfg, '/world/'+cfg['world']+'/control', 'WorldControl', 'pause: true')
        finally:
            try:
                recorder.communicate(input=b'q\n', timeout=cfg['shutdown_timeout'])
            except subprocess.TimeoutExpired:
                recorder.kill()
                recorder.wait()
                raise
    info = subprocess.check_output(['ffprobe', '-v', 'error', '-show_streams', '-show_format',
        '-of', 'json', str(video)], text=True)
    metadata = json.loads(info)
    stream = next(s for s in metadata['streams'] if s['codec_type'] == 'video')
    result = json.loads((output/'results.json').read_text())
    assert result['passed'], '真实 GUI 仿真未通过全部检查'
    assert stream['width'] >= cfg['minimum_video_width'] and stream['height'] >= cfg['minimum_video_height']
    # 平地启停验收没有路线 task，使用事件跨度核对真实录制长度。
    span = (result['task']['end_time']-result['task']['start_time'] if 'task' in result
            else result['events'][-1]['time']-result['events'][0]['time'])
    assert float(metadata['format']['duration']) >= span
    return dict(passed=True, source=('Gazebo Classic 11 / gzserver / gzclient' if cfg.get('simulator') == 'classic'
        else 'Gazebo Fortress GUI / Ogre2')+' / actual window capture',
        capture_command=command, window_id=target, video=str(video), metadata=metadata, all_checks=result['checks'])


def run(args: argparse.Namespace, cfg: dict[str, Any]) -> None:
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    share = Path(get_package_share_directory('go1_gazebo'))
    if cfg.get('simulator') != 'classic':
        shutil.copyfile(share/'config/gazebo_gui.config', output/'gazebo_gui.config')
    env = dict(os.environ, ROS_DOMAIN_ID=str(cfg['domain']), IGN_PARTITION='go1_'+output.name,
        ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR=str(output/'ros_logs'))
    if cfg.get('simulator') == 'classic':
        env['GAZEBO_MASTER_URI'] = f'http://{configuration()["classic"]["master_host"]}:{cfg["classic_master_port"]}'
    # 两种录制共用真实 GUI 采集及同一清理流程，不生成遥测动画代替物理画面。
    launch = 'locomotion_check' if args.scene == 'flat' else 'combined_check'
    command = ['ros2', 'launch', 'go1_gazebo', launch+'.launch.py', 'gui:=true',
        'auto_shutdown:=false', 'output_dir:='+str(output)]
    if args.scene == 'combined':
        command.append('paused:='+str(cfg.get('simulator') != 'classic').lower())
    if args.terrain:
        command.append('config:='+str(args.terrain.resolve()))
    tracked: dict[int, float] = {}
    record: dict[str, Any] = dict(passed=False, command=command, error='录制尚未完成')
    with (output/'launch.log').open('w') as log:
        process = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            record = capture(output, cfg, env, process, tracked)
            if args.keep_open:
                record.update(command=command, capture_settings=cfg, tracked_pids=tracked, kept_open=True)
                write_json(output/'recording.json', record)
                print('录像完成，Gazebo 已暂停；关闭该窗口或 Ctrl-C 后自动清理本次进程。', flush=True)
                while process.poll() is None and window(env, process, tracked) is not None:
                    time.sleep(cfg['poll_seconds'])
        except (OSError, ValueError, RuntimeError, TimeoutError, AssertionError, subprocess.SubprocessError) as exc:
            record['error'] = str(exc)
            raise
        finally:
            children(process, tracked)
            record.update(command=command, capture_settings=cfg, tracked_pids=tracked,
                          kept_open=False)
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=cfg['shutdown_timeout'])
            except subprocess.TimeoutExpired:
                record['launch_shutdown_timeout'] = True
            # Gazebo 的 Ruby 启动器可能先退出，继续清理其已记录的 GUI/服务端子进程。
            if living(tracked):
                record['cleanup_survivors'] = stop(process, tracked, cfg['shutdown_timeout'])
            record['remaining_pids'] = [p.pid for p in living(tracked)]
            record['passed'] = record['passed'] and not record['remaining_pids']
            write_json(output/'recording.json', record)
    print('Gazebo 实际窗口录像已保存：'+str(output/'gazebo.mp4'), flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--terrain', type=Path)
    parser.add_argument('--scene', choices=['flat', 'combined'], default='combined')
    parser.add_argument('--keep-open', action='store_true', help='录像后保留暂停的真实 Gazebo 窗口供检查')
    args = parser.parse_args()
    share = Path(get_package_share_directory('go1_gazebo'))
    cfg = yaml.safe_load((share/'config/gazebo_record.yaml').read_text())
    cfg['simulator'] = configuration().get('simulator', 'fortress')
    run(args, cfg)


if __name__ == '__main__':
    main()

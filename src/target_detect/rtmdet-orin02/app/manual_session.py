#!/usr/bin/env python3
"""Explicit start/stop session. No boot recording and no camera USB resets."""
import argparse
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import shutil
import signal
import socket
import subprocess
import tempfile
import threading
import time
import uuid

# Reuse the installed, verified ROS startup/shutdown helpers, not its boot runner.
import autostart as existing

APP = Path(__file__).resolve().parent
MODEL = APP.parent / 'model'
ROOT = Path('/root/data/rtmdet_recordings')
STATUS = APP.parent / 'manual_status.json'
PID = Path('/run/lock/rtmdet-manual-session.pid')
STOP = existing.STOPPING
MIN_START = 6 * 1024**3
MIN_RUN = 5 * 1024**3
RECORD_SECONDS = 60
SESSION_ID = uuid.uuid4().hex
TOPICS = ('/camera/color/image_raw', '/camera/color/camera_info',
          '/rtmdet_tiny/annotated/compressed', '/rtmdet_tiny/stats',
          '/rtmdet_tiny/gpu_usage')


def state(phase, message, **extra):
    value = dict(phase=phase, message=message, session=SESSION_ID,
                 updated=datetime.now().astimezone().isoformat(timespec='seconds'), **extra)
    pending = STATUS.with_suffix('.tmp')
    pending.write_text(json.dumps(value, ensure_ascii=False))
    os.replace(str(pending), str(STATUS))
    print(json.dumps(value, ensure_ascii=False), flush=True)


def current():
    try:
        return json.loads(STATUS.read_text())
    except (OSError, ValueError):
        return {'phase': 'idle', 'message': '尚未启动本次录制'}


def health_problem(snapshot, now):
    if now - snapshot.get('updated', 0) > 10:
        return '图像状态监测超过10秒未更新'
    for name, label in [('raw', '原始RGB'), ('annotated', '检测画面')]:
        item = snapshot.get(name, {})
        if now - item.get('last', 0) > 10:
            return label + '超过10秒没有新帧'
        age = item.get('age')
        # The detector preserves the input header. Old source stamps flag stale data.
        if age is not None and age > 10:
            return label + '时间戳持续落后超过10秒（也需检查系统/ROS时钟）'
    return None


def usb_speed():
    for p in Path('/sys/bus/usb/devices').glob('*'):
        try:
            if (p / 'idVendor').read_text().strip() == '8086' and (p / 'idProduct').read_text().strip() == '0b5c':
                return (p / 'speed').read_text().strip()
        except OSError:
            pass
    return '未知'


def stop():
    with PID.open('a+') as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
            print(json.dumps(current(), ensure_ascii=False))
            return
        except BlockingIOError:
            pass
        handle.seek(0)
        text = handle.read().strip()
        if not text.isdecimal():
            raise RuntimeError('会话PID无效；未发送停止信号')
        pid = int(text)
        try:
            command = Path('/proc/{}/cmdline'.format(pid)).read_bytes().split(b'\0')
            if os.fsencode(str(Path(__file__).resolve())) not in command or b'run' not in command:
                raise RuntimeError('PID不是本工具的录制进程；未发送停止信号')
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            return
        deadline = time.monotonic() + 170
        while time.monotonic() < deadline:
            try:
                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                print(json.dumps(current(), ensure_ascii=False))
                return
            except BlockingIOError:
                time.sleep(0.25)
        raise RuntimeError('停止超时；请保留.active文件并检查日志，不能直接断电')


def record(live, env, output):
    health = output / 'frame_health.json'
    bag = monitor = observer = None
    problem = None
    closed = False
    started = False
    timed_stop = False
    try:
        observer = subprocess.Popen(existing.ros_command('/usr/bin/python3', '-u',
                                    str(APP / 'frame_health.py'), str(health)),
                                    env=env, start_new_session=True)
        monitor = subprocess.Popen(['/usr/bin/python3', '-u', str(APP / 'resource_monitor.py'), str(output)],
                                   start_new_session=True)
        bag = subprocess.Popen(existing.ros_command('/opt/ros/noetic/lib/rosbag/record',
                               '--min-space=5G', '--buffsize=256',
                               '-O', str(output / 'rgb_detect.bag'), *TOPICS),
                               env=env, start_new_session=True)
        beginning = time.monotonic()
        snapshot = {}
        while not STOP.wait(1):
            if time.monotonic() - beginning >= RECORD_SECONDS:
                timed_stop = True
                break
            for name, process in [('相机/检测', live), ('录包', bag), ('图像监测', observer), ('资源监测', monitor)]:
                if process.poll() is not None:
                    raise RuntimeError('{}进程已退出，状态{}'.format(name, process.returncode))
            if shutil.disk_usage(ROOT).free < MIN_RUN:
                raise RuntimeError('剩余空间低于5GiB，已停止并尝试封包')
            try:
                snapshot = json.loads(health.read_text())
            except (OSError, ValueError):
                snapshot = {}
            now = time.monotonic()
            issue = health_problem(snapshot, now)
            if now - beginning > 12 and issue:
                raise RuntimeError(issue + '；已停止录制并尝试封包')
            active = list(output.glob('*.bag.active'))
            if not started:
                growing = any(p.stat().st_size > 4096 for p in active if p.exists())
                both = all(snapshot.get(name, {}).get('last', 0) > beginning for name in ['raw', 'annotated'])
                if growing and both:
                    started = True
                elif now - beginning > 20:
                    raise RuntimeError('录包没有确认开始：未发现增长的数据包或两路新图像')
            if started:
                state('recording', '正在录制原始RGB和带框检测图像', directory=str(output),
                      usb_mbps=usb_speed(), health=snapshot,
                      seconds_left=max(0, int(RECORD_SECONDS - (now - beginning))),
                      free_gib=round(shutil.disk_usage(ROOT).free / 1024**3, 1))
            # Flush every five seconds. Power loss can still damage the current segment.
            if int(now - beginning) % 5 == 0:
                for p in output.glob('*.bag*'):
                    if p.is_file():
                        existing.sync_path(p)
    except Exception as exc:
        problem = str(exc)
    finally:
        message = ('已达到60秒，正在自动封包并关闭相机和检测，请勿断电'
                   if timed_stop else '正在停止录包并封包，请勿断电')
        state('stopping', problem or message, directory=str(output))
        if bag is not None:
            existing.end_process(bag, signal.SIGINT, timeout=30)
        for process in [observer, monitor]:
            if process is not None:
                existing.end_process(process, signal.SIGTERM, timeout=5)
        bags = sorted(output.glob('*.bag'))
        active = list(output.glob('*.active'))
        if active or not bags:
            problem = (problem + '；' if problem else '') + '封包未确认，请保留目录及.active文件'
        else:
            # Read indexes, confirm both streams exist in the completed recording.
            code = '''import json, sys, rosbag
counts = {}
for path in sys.argv[1:]:
    with rosbag.Bag(path) as bag:
        for name, info in bag.get_type_and_topic_info().topics.items():
            counts[name] = counts.get(name, 0) + info.message_count
print(json.dumps(counts))
if not all(counts.get(t, 0) for t in ['/camera/color/image_raw', '/rtmdet_tiny/annotated/compressed']):
    sys.exit('Missing raw or annotated images')
'''
            result = subprocess.run(existing.ros_command('/usr/bin/python3', '-c', code, *map(str, bags)),
                                    env=env, capture_output=True, text=True, timeout=30)
            (output / 'bag_validation.txt').write_text(result.stdout + result.stderr)
            if result.returncode:
                problem = (problem + '；' if problem else '') + '数据包图像内容检查未通过'
            else:
                closed = True
        for p in output.glob('*'):
            if p.is_file():
                existing.sync_path(p)
        existing.sync_path(output)
    return problem, closed


def run():
    signal.signal(signal.SIGTERM, lambda *_: STOP.set())
    signal.signal(signal.SIGINT, lambda *_: STOP.set())
    with PID.open('a+') as handle:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        handle.seek(0)
        handle.truncate()
        handle.write(str(os.getpid()))
        handle.flush()
        output = None
        problem = None
        closed = False
        try:
            ROOT.mkdir(exist_ok=True)
            # Same directory locks as the original recorder: cannot record twice.
            with existing.lock_directory(Path('/root/data')), existing.lock_directory(ROOT):
                if shutil.disk_usage(ROOT).free < MIN_START:
                    raise RuntimeError('启动要求至少6GiB剩余空间；不会自动删除文件')
                with socket.socket() as sock:
                    sock.bind(('127.0.0.1', 11321))
                output = Path(tempfile.mkdtemp(prefix='manual_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '_', dir=str(ROOT)))
                stage = output / 'runtime'
                stage.mkdir()
                for name in ['d455_rgb.launch', 'orin02_live.sh', 'rtmdet_live_node.py']:
                    shutil.copy2(APP / name, stage / name)
                overlay = APP / 'foxglove_overlay'
                if overlay.is_dir():
                    shutil.copytree(str(overlay), str(stage / overlay.name), symlinks=True)
                env = dict(os.environ, ROS_MASTER_URI='http://127.0.0.1:11321', ROS_IP='127.0.0.1',
                           ROS_LOG_DIR=str(stage / 'ros_logs'), RTMDET_OPTIONAL_FOXGLOVE='1')
                env.pop('ROS_HOSTNAME', None)
                state('starting', '正在打开D455并加载RTMDet，尚未确认录包', directory=str(output))
                with subprocess.Popen(['bash', str(stage / 'orin02_live.sh'), str(MODEL), '127.0.0.1'],
                                      env=env, start_new_session=True) as live:
                    try:
                        existing.wait_for_image(live, env)
                        if not STOP.is_set():
                            problem, closed = record(live, env, output)
                    finally:
                        existing.end_process(live, signal.SIGTERM, timeout=65)
        except Exception as exc:
            problem = str(exc)
        if problem:
            state('error', problem, directory=str(output) if output else None, bag_closed=closed)
            raise SystemExit(1)
        state('stopped', '录制结束，数据包已封包并检查' if closed else '已停止，未开始录包',
              directory=str(output) if output else None, bag_closed=closed)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['run', 'stop', 'status'])
    action = parser.parse_args().action
    if action == 'status':
        print(json.dumps(current(), ensure_ascii=False))
    elif action == 'stop':
        stop()
    else:
        run()

#!/usr/bin/env python3
"""Start only tactile calibration and GUI, with one verified experiment disk."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import uuid
import xmlrpc.client

from experiment_storage import select

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'src/alicia_flexible_grasp_supervisor'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backend', choices=('ssd', 'sanstand'), default='ssd')
    args = parser.parse_args()
    storage = select(args.backend)
    binding = storage.validate()
    if os.statvfs(storage.base).f_bavail * os.statvfs(storage.base).f_frsize < 1024**3:
        raise RuntimeError('记录盘剩余不足 1 GiB')
    port = Path('/dev/alicia_skin')
    if not port.exists():
        raise RuntimeError('电子皮肤串口不存在')
    owners = subprocess.run(['fuser', str(port.resolve())], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if owners.returncode == 0 or owners.stdout.strip():
        raise RuntimeError('串口已被占用，未启动重复读取者：' + owners.stdout.strip())
    if owners.returncode != 1:
        raise RuntimeError('无法核验串口占用：' + owners.stderr)
    session = storage.ros_log_root / ('tactile_calibration_' + time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()) + '_' + uuid.uuid4().hex[:6])
    env = dict(os.environ, **storage.environment(session, session=session))
    session.mkdir()
    package_paths = [str(ROOT/'src'), '/opt/ros/noetic/share']
    env['ROS_PACKAGE_PATH'] = ':'.join(package_paths)
    python_paths = [str(PACKAGE/'src'), str(PACKAGE), str(ROOT/'src/Electronic-Skin-ML'),
                    str(ROOT/'devel/lib/python3/dist-packages'),
                    str(ROOT.parents[1]/'devel/lib/python3/dist-packages'),
                    '/opt/ros/noetic/lib/python3/dist-packages']
    env['PYTHONPATH'] = ':'.join(python_paths + [os.environ.get('PYTHONPATH', '')])
    env['PYTHONDONTWRITEBYTECODE'] = '1'
    env['ALICIA_STORAGE_BACKEND'] = storage.backend
    env['ROS_MASTER_URI'] = 'http://localhost:11311'
    files = [Path(__file__), ROOT/'tools/experiment_storage.py', PACKAGE/'scripts/tactile_calibration_node.py',
             PACKAGE/'src/alicia_flexible_grasp/tactile/calibration_session.py',
             PACKAGE/'gui/main_gui.py', PACKAGE/'gui/widgets/tactile_calibration_widget.py']
    manifest = dict(created=time.time(), binding=binding, launcher_pid=os.getpid(),
                    sources={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
                    device=dict(port=str(port), realpath=str(port.resolve()), baudrate=4000000, left=2, right=1),
                    upload_enabled=False, delete_enabled=False, archive_policy='local_only',
                    robot_started=False, firmware_written=False)
    children, logs = [], []
    def start(name, command):
        storage.validate(session, expected=binding)
        log = (session/(name+'.log')).open('a')
        logs.append(log)
        process = subprocess.Popen(command, cwd=str(ROOT), env=env, stdout=log, stderr=subprocess.STDOUT)
        children.append(process)
        manifest.setdefault('processes', {})[name] = dict(pid=process.pid, command=command)
        (session/'session.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
        return process
    socket.setdefaulttimeout(1.0)
    master = xmlrpc.client.ServerProxy(env['ROS_MASTER_URI'])
    def master_ready():
        try:
            return master.getPid('/tactile_calibration_launcher')[0] == 1
        except Exception:
            return False
    def stop_signal(_sig, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop_signal)
    try:
        if not master_ready():
            start('roscore', ['/opt/ros/noetic/bin/roscore'])
            for _ in range(40):
                if master_ready():
                    break
                time.sleep(0.25)
            else:
                raise RuntimeError('ROS master 未就绪')
        master.setParam('/tactile_calibration_launcher', '/gui/start_on_tactile_calibration', True)
        master.setParam('/tactile_calibration_launcher', '/gui/window_title', 'Alicia-D 上位机 · 电子皮肤标定')
        worker = start('calibration', [sys.executable, str(PACKAGE/'scripts/tactile_calibration_node.py')])
        for _ in range(60):
            if worker.poll() is not None:
                raise RuntimeError('采集进程退出，参见 calibration.log')
            if (session/'latest.json').exists():
                break
            time.sleep(0.2)
        else:
            raise RuntimeError('没有收到采集心跳')
        gui = start('gui', [sys.executable, str(PACKAGE/'gui/main_gui.py')])
        print(json.dumps(dict(session=str(session), processes=manifest['processes']), ensure_ascii=False), flush=True)
        while worker.poll() is None:
            storage.validate(session, expected=binding)
            if gui.poll() is not None and not manifest.get('gui_closed'):
                manifest['gui_closed'] = time.time()
                (session/'session.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
                print('GUI closed; tactile acquisition continues.', flush=True)
            time.sleep(1)
        raise RuntimeError('采集进程结束')
    finally:
        for process in reversed(children):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.terminate()
        for log in logs:
            log.close()


if __name__ == '__main__':
    main()

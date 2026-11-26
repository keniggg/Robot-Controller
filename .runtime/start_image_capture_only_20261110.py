#!/usr/bin/env python3
"""Start only RGB-D + GUI, bind logs to SSD, and monitor that disk identity."""
import datetime
import hashlib
import json
import os
from pathlib import Path
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import time
import uuid
import xmlrpc.client

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
from experiment_storage import select


def write_json(path, value):
    raw = (json.dumps(value, ensure_ascii=False, indent=2) + '\n').encode()
    temporary = path.with_suffix('.tmp')
    with temporary.open('wb') as stream:
        stream.write(raw)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(str(temporary), str(path))


def prepare():
    selected = select('ssd')
    selected.validate()
    policy = json.loads((selected.maintenance_root / 'storage_control.json').read_text())
    archive = json.loads((selected.archive_root / 'archive_config.json').read_text())
    assert policy['archive_policy'] == 'local_only'
    assert archive['upload_enabled'] is False and archive['delete_enabled'] is False
    free = shutil.disk_usage(selected.mount).free
    assert free >= archive['min_free_bytes'], 'Insufficient space on selected SSD; no fallback'
    socket.setdefaulttimeout(2.0)
    master_uri = os.environ.get('ROS_MASTER_URI', 'http://localhost:11311')
    try:
        state = xmlrpc.client.ServerProxy(master_uri).getSystemState('/image_capture_start_observer')
    except (OSError, xmlrpc.client.Error):
        state = None
    if state is not None and state[0] == 1:
        nodes = {node for section in state[2] for _, owners in section for node in owners}
        assert not nodes.intersection({'/supervisor_camera', '/alicia_supervisor_gui'}), 'Camera or GUI already running; avoid duplicate ownership'
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    session = selected.ros_log_root / ('image_capture_only_' + stamp + '_' + uuid.uuid4().hex[:6])
    identity = selected.validate(session)
    session.mkdir()
    for part in ('core_ros', 'ros_home', 'cache'):
        (session / part).mkdir()
    # ROS logs its launch environment; never pass unrelated API credentials.
    sensitive = ('API_KEY', 'ACCESS_KEY', 'PRIVATE_KEY', 'TOKEN', 'PASSWORD', 'SECRET', 'AUTHORIZATION')
    env = {key: value for key, value in os.environ.items()
           if not any(marker in key.upper() for marker in sensitive)}
    env.update(selected.environment(session / 'core_ros', session=session))
    env.update({'ROS_HOME':str(session / 'ros_home'), 'XDG_CACHE_HOME':str(session / 'cache'),
                'QT_QPA_PLATFORM':'xcb', 'QT_X11_NO_MITSHM':'1', 'PYTHONDONTWRITEBYTECODE':'1',
                'OPENBLAS_NUM_THREADS':'1', 'OMP_NUM_THREADS':'1'})
    sources = ['src/alicia_flexible_grasp_supervisor/launch/image_capture.launch',
               'src/alicia_flexible_grasp_supervisor/config/camera.yaml',
               'src/alicia_flexible_grasp_supervisor/config/gui_config.yaml',
               'src/alicia_flexible_grasp_supervisor/gui/main_gui.py',
               'src/alicia_flexible_grasp_supervisor/gui/image_capture_store.py',
               'src/alicia_flexible_grasp_supervisor/gui/widgets/image_capture_widget.py',
               'src/alicia_flexible_grasp_supervisor/scripts/camera_node.py']
    record = dict(started_utc=stamp, source_root=str(ROOT), storage=identity, free_bytes=free,
                  scope='RGB-D camera and integrated image-capture GUI only',
                  arm_enable_authorized=False, motion_authorized=False, temperature_queries_authorized=False,
                  capture_root='/home/zhuyupei/alicia_ws_full', master_uri=master_uri,
                  source_sha256={name:hashlib.sha256((ROOT / name).read_bytes()).hexdigest() for name in sources})
    write_json(session / 'invocation.json', record)
    with (session / 'supervisor.stdout.log').open('ab', buffering=0) as log:
        process = subprocess.Popen([sys.executable, str(Path(__file__).resolve()), '--supervise', str(session)],
                                   cwd=str(ROOT), env=env, stdin=subprocess.DEVNULL,
                                   stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    write_json(session / 'supervisor.json', {'pid':process.pid, 'script':str(Path(__file__).resolve())})
    print(json.dumps({'session':str(session), 'supervisor_pid':process.pid, 'storage':identity}, ensure_ascii=False))


def supervise(session):
    selected = select('ssd')
    invocation = json.loads((session / 'invocation.json').read_text())
    identity = invocation['storage']
    selected.validate(session, expected=identity)
    launch = ROOT / 'src/alicia_flexible_grasp_supervisor/launch/image_capture.launch'
    command = 'source ' + shlex.quote(str(ROOT / 'devel/setup.bash')) + '\nexec roslaunch ' + shlex.quote(str(launch))
    with (session / 'roslaunch.stdout.log').open('ab', buffering=0) as log:
        child = subprocess.Popen(['/bin/bash', '-c', command], cwd=str(ROOT),
                                 stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                 start_new_session=True)
        write_json(session / 'process.json', {'roslaunch_pid':child.pid, 'launch':str(launch)})
        reason = 'roslaunch_exited'
        try:
            while child.poll() is None:
                selected.validate(session, expected=identity)
                time.sleep(2.0)
        except Exception as exc:
            reason = 'storage_unavailable: ' + str(exc)
            print(reason, flush=True)
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=12.0)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGTERM)
        try:
            selected.validate(session, expected=identity)
            write_json(session / 'exit.json', {'returncode':child.poll(), 'reason':reason})
        except Exception:
            pass  # No fallback storage on disk loss or identity change.


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--supervise':
        supervise(Path(sys.argv[2]))
    else:
        prepare()

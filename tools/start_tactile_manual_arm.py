#!/usr/bin/env python3
"""Attach the existing manual arm driver to one tactile calibration session.

Requests positive enable using the existing driver. Sends no joint targets.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from experiment_storage import select

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    args = parser.parse_args()
    storage = select(path=args.session)
    binding = storage.validate(args.session)
    initial = json.loads((args.session/'session.json').read_text())
    if initial['binding'] != binding:
        raise RuntimeError('Session disk identity differs')
    port = Path('/dev/alicia_arm')
    if not port.exists() or port.resolve() == Path('/dev/alicia_skin').resolve():
        raise RuntimeError('Expected distinct arm port is missing')
    props = subprocess.check_output(['udevadm','info','--query=property','--name='+str(port)], text=True)
    if 'ID_SERIAL_SHORT=5B3D052693' not in props.splitlines():
        raise RuntimeError('Arm USB identity differs')
    owners = subprocess.run(['fuser', str(port.resolve())], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if owners.returncode != 1 or owners.stdout.strip():
        raise RuntimeError('Arm port occupied or ownership query failed: '+owners.stdout+owners.stderr)
    built = json.loads((args.session/'manual_arm_build.json').read_text())
    binary = ROOT/'devel/lib/alicia_d_driver/alicia_d_driver_node'
    if built['returncode'] != 0 or hashlib.sha256(binary.read_bytes()).hexdigest() != built['binary_sha256']:
        raise RuntimeError('Current binary does not match this build receipt')
    for name, digest in built['sources'].items():
        if hashlib.sha256(Path(name).read_bytes()).hexdigest() != digest:
            raise RuntimeError('Driver source changed after build: '+name)
    env = dict(os.environ, **storage.environment(args.session, session=args.session))
    env['ROS_MASTER_URI'] = 'http://localhost:11311'
    env['ROS_PACKAGE_PATH'] = str(ROOT/'src')+':/opt/ros/noetic/share'
    env['CMAKE_PREFIX_PATH'] = str(ROOT/'devel')+':/opt/ros/noetic'
    env['LD_LIBRARY_PATH'] = str(ROOT/'devel/lib')+':/opt/ros/noetic/lib:'+env.get('LD_LIBRARY_PATH','')
    env['PYTHONPATH'] = str(ROOT/'devel/lib/python3/dist-packages')+':/opt/ros/noetic/lib/python3/dist-packages:'+env.get('PYTHONPATH','')
    launch = ROOT/'src/real-arm/alicia_d_driver/launch/alicia_d_driver.launch'
    command = ['/opt/ros/noetic/bin/roslaunch', str(launch), 'auto_torque_on_startup:=true']
    manifest = dict(time=time.time(), command=command, source_launch=str(launch),
                    launch_sha256=hashlib.sha256(launch.read_bytes()).hexdigest(),
                    binary_sha256=built['binary_sha256'], usb_properties=props,
                    storage=binding, joint_targets_sent_by_launcher=False,
                    software_temperature_monitoring_enabled=False, temperature_poll_rate_hz=0.0)
    with (args.session/'manual_arm.log').open('a') as stream:
        process = subprocess.Popen(command, cwd=ROOT, env=env, stdout=stream, stderr=subprocess.STDOUT)
        manifest['roslaunch_pid'] = process.pid
        (args.session/'manual_arm_session.json').write_text(json.dumps(manifest, indent=2))
        print(json.dumps(manifest, indent=2), flush=True)
        try:
            while process.poll() is None:
                storage.validate(args.session, expected=binding)
                time.sleep(1)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=5)
        if process.returncode:
            raise RuntimeError('Driver launch exited; see manual_arm.log')


if __name__ == '__main__':
    main()

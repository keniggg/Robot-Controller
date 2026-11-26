#!/usr/bin/env python3
"""Single serial owner for supervised tactile calibration; no robot interfaces."""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import queue
import sys
import termios
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
sys.path.insert(0, str(ROOT.parent / 'Electronic-Skin-ML'))

import rospy
from std_msgs.msg import String
from tactile_sdk import TactilePressureSDK
from alicia_flexible_grasp.robot.experiment_storage_binding import select_storage
from alicia_flexible_grasp.tactile.calibration_session import (
    CalibrationEvidence, summarize_capture, validate_values,
)
from alicia_flexible_grasp.tactile.calibration_mask import TemporaryAdMask


class CalibrationNode:
    # Firmware may return a buffered pressure frame after acknowledging a new
    # value type. Drain successful reads before labelling data with that type.
    MODE_SETTLE_SEC = 1.0
    MODE_DISCARD_READS = 2

    def __init__(self):
        self.session = Path(os.environ['ALICIA_SESSION_LOG_DIR'])
        self.storage = select_storage()
        self.identity = self.storage.validate(self.session)
        self.commands = queue.Queue(maxsize=16)
        self.seen = set()
        self.evidence = CalibrationEvidence()
        self.capture = None
        self.last_result = {}
        self.seq = 0
        self.errors = 0
        self.hz = 20.0
        self.pub = rospy.Publisher('/tactile/calibration/status', String, queue_size=1, latch=True)
        self.sub = rospy.Subscriber('/tactile/calibration/command', String, self.enqueue, queue_size=16)
        self.sdk = TactilePressureSDK(rospy.get_param('~port', '/dev/alicia_skin'),
                                     baudrate=4000000, timeout=0.15)
        self.sdk.connect()
        serial = self.sdk._transport._serial
        serial.exclusive = True
        fcntl.ioctl(serial.fileno(), termios.TIOCEXCL)
        self.addresses = {'left': 2, 'right': 1}
        self.modes = {}
        self.mode_transitions = {}
        self.original_modes = {}
        self.mask_override = None
        self._closed = False
        for side, address in self.addresses.items():
            self.sdk._addr_ref[0] = address
            mode = self.sdk.config.get_pressure_value_type()
            if mode not in (0, 1):
                raise ValueError('Unsupported value type: %s' % mode)
            self.modes[side] = self.original_modes[side] = mode
        self.log = (self.session / 'frames.jsonl').open('a', buffering=1)
        self.events = (self.session / 'events.jsonl').open('a', buffering=1)
        self.event('connected', dict(pid=os.getpid(), modes=self.modes, addresses=self.addresses,
                                     device=os.path.realpath(self.sdk._transport.port), storage=self.identity))
        # Process-local opt-in cannot leak through persistent ROS parameters
        # into another acquisition instance after this worker exits.
        override = os.environ.get('ALICIA_TACTILE_LEFT_AD_MASK')
        if override is not None:
            self.mask_override = TemporaryAdMask(self.sdk, self._mask_journal)
            try:
                expected = os.environ.get('ALICIA_TACTILE_EXPECTED_LEFT_AD_MASK')
                self.mask_override.apply(int(override), None if expected is None else int(expected))
                self.mode_transitions['left'] = dict(
                    ready_after=time.monotonic() + self.MODE_SETTLE_SEC, discarded_reads=0)
            except BaseException:
                self.close()
                raise

    def _mask_journal(self, kind, state):
        self.atomic('mask_override.json', state)
        self.event(kind, state)

    def enqueue(self, message):
        try:
            request = json.loads(message.data)
            if not isinstance(request, dict) or not isinstance(request.get('id'), str):
                return
            self.commands.put_nowait(request)
        except (ValueError, queue.Full):
            rospy.logwarn('Invalid command or calibration queue full')

    def event(self, kind, data):
        self.events.write(json.dumps(dict(time=time.time(), kind=kind, data=data), ensure_ascii=False) + '\n')

    def atomic(self, name, value):
        self.storage.validate(self.session, expected=self.identity)
        target = self.session / name
        tmp = target.with_suffix(target.suffix + '.tmp')
        raw = json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False).encode()
        with tmp.open('wb') as stream:
            stream.write(raw)
            stream.flush()
            os.fsync(stream.fileno())
        tmp.replace(target)
        if hashlib.sha256(target.read_bytes()).digest() != hashlib.sha256(raw).digest():
            raise OSError('Saved evidence readback mismatch')

    def command(self, req):
        rid = req['id']
        if rid in self.seen:
            return
        self.seen.add(rid)
        self.event('command', req)
        try:
            if self.capture:
                raise ValueError('采样正在进行，请等待结束')
            action = req.get('action')
            side = req.get('side', 'left')
            if side not in self.addresses:
                raise ValueError('无效侧别')
            if action in ('capture', 'fit', 'compare_units'):
                if self.modes[side] not in (0, 1):
                    raise ValueError('数据单位未读回确认，请重新切换单位')
                if side in self.mode_transitions:
                    raise ValueError('数据单位切换缓冲尚未结束，请等待该侧新鲜数据')
            if action == 'mode':
                mode = req.get('mode')
                if type(mode) is not int or mode not in (0, 1):
                    raise ValueError('无效数据单位')
                self.sdk._addr_ref[0] = self.addresses[side]
                self.modes[side] = None
                self.mode_transitions.pop(side, None)
                self.sdk.config.set_pressure_value_type(mode)
                actual = self.sdk.config.get_pressure_value_type()
                if actual != mode:
                    raise ValueError('数据单位读回不一致')
                self.modes[side] = mode
                self.mode_transitions[side] = dict(
                    ready_after=time.monotonic() + self.MODE_SETTLE_SEC, discarded_reads=0)
                self.last_result = dict(id=rid, ok=True, message='数据单位已读回确认，等待切换缓冲结束')
            elif action == 'capture':
                role = req.get('role')
                mass = float(req.get('mass_g', 0))
                fixture = str(req.get('fixture', '')).strip()
                if role not in ('baseline', 'train', 'validation', 'unload'):
                    raise ValueError('无效采样用途')
                if role in ('train', 'validation') and (not req.get('load_path_confirmed') or not fixture or not 0 < mass <= 10000):
                    raise ValueError('先确认已知载荷、夹具说明和完整加载路径')
                self.capture = dict(request=req, start=time.monotonic(), frames=[],
                                    side=side, mode=self.modes[side], role=role, mass_g=mass, fixture=fixture)
                self.last_result = dict(id=rid, ok=True, message='开始采集之后 5 秒的新鲜数据')
            elif action == 'fit':
                result = self.evidence.fit(side, self.modes[side])
                self.atomic('candidate_%s_%d.json' % (side, self.modes[side]), result)
                self.last_result = dict(id=rid, ok=True, message='候选已保存；训练误差 %.2f mN，独立验证载荷 %d 级；尚未应用' % (result['train_rms_mn'], result['independent_validation_loads']))
            elif action == 'compare_units':
                result = self.evidence.compare_units(side, self.modes[side])
                result['address'] = self.addresses[side]
                self.atomic('unit_comparison_%s.json' % side, result)
                self.last_result = dict(id=rid, ok=True, message=(
                    '已保存整面净和核对：按 N 解读平均绝对相对误差 %.2f%%，按 mN 解读 %.2f%%。' % (
                        result['mean_abs_relative_error_if_n_pct'], result['mean_abs_relative_error_if_mn_pct'])))
            else:
                raise ValueError('未知标定操作')
        except Exception as exc:
            self.last_result = dict(id=rid, ok=False, message=str(exc))
        self.event('result', self.last_result)

    def read_side(self, side, address):
        try:
            if self.modes[side] not in (0, 1):
                raise ValueError('数据单位未读回确认，请重新切换单位')
            self.sdk._addr_ref[0] = address
            values = validate_values(self.sdk.pressure.read_all().values)
            transition = self.mode_transitions.get(side)
            if transition is not None:
                transition['discarded_reads'] += 1
                if (time.monotonic() < transition['ready_after'] or
                        transition['discarded_reads'] <= self.MODE_DISCARD_READS):
                    return dict(valid=False, address=address, mode=self.modes[side],
                                reason='mode_settling', error='数据单位切换缓冲中，当前帧不参与采样')
                del self.mode_transitions[side]
                self.event('mode_ready', dict(side=side, mode=self.modes[side],
                                             discarded_reads=transition['discarded_reads'] - 1))
            return dict(valid=True, address=address, mode=self.modes[side],
                        unit='ADC' if self.modes[side] == 0 else 'device_mN_unverified',
                        ad_mask=(self.mask_override.snapshot()['current']
                                 if side == 'left' and getattr(self, 'mask_override', None) else None),
                        values=values.tolist(), total=float(values.sum()),
                        max_index=int(values.argmax()), peak=float(values.max()),
                        sample_time=time.time())
        except Exception as exc:
            self.errors += 1
            return dict(valid=False, address=address, mode=self.modes[side], error=str(exc))

    def complete_capture(self):
        c = self.capture
        try:
            summary = summarize_capture(c['frames'], 5.0, self.hz)
            record = self.evidence.add(c['side'], c['mode'], summary, c['role'], c['mass_g'], c['fixture'])
            self.atomic('samples.json', self.evidence.samples)
            self.event('sample', record)
            message = '采样完成：%d 帧，总量 %.2f，标准差 %.2f（%s）' % (
                summary['samples'], summary['total_mean'], summary['total_std'],
                'ADC 计数' if c['mode'] == 0 else 'SDK 标称 mN，比例待实测')
            self.last_result = dict(id=c['request']['id'], ok=True, message=message)
        except Exception as exc:
            self.last_result = dict(id=c['request']['id'], ok=False, message='采样未接纳：' + str(exc))
        self.event('result', self.last_result)
        self.capture = None

    def spin(self):
        next_check = 0.0
        next_heartbeat = 0.0
        previous = None
        while not rospy.is_shutdown():
            started = time.monotonic()
            if started >= next_check:
                self.storage.validate(self.session, expected=self.identity)
                if os.statvfs(self.session).f_bavail * os.statvfs(self.session).f_frsize < 1024**3:
                    raise OSError('记录盘可用空间低于 1 GiB，停止采集，无跨盘回退')
                next_check = started + 1.0
            try:
                self.command(self.commands.get_nowait())
            except queue.Empty:
                pass
            data = {}
            for side, address in self.addresses.items():
                data[side] = self.read_side(side, address)
            now = time.monotonic()
            if self.capture:
                side = self.capture['side']
                if data[side]['valid']:
                    self.capture['frames'].append((now, data[side]['values']))
                if now - self.capture['start'] >= 5.0:
                    self.complete_capture()
            self.seq += 1
            status = dict(schema=1, time=time.time(), pid=os.getpid(), seq=self.seq,
                          hz=1.0 / (now-previous) if previous is not None else 0.0,
                          errors=self.errors, session=str(self.session), sides=data,
                          capture=None if not self.capture else dict(side=self.capture['side'], role=self.capture['role'],
                              elapsed_sec=now-self.capture['start'], duration_sec=5),
                          last_result=self.last_result,
                          baselines={key: r['id'] for key, r in self.evidence.baselines.items()},
                          calibration_mask=self.mask_override.snapshot() if self.mask_override else None,
                          sample_count=len(self.evidence.samples), firmware_written=False)
            previous = now
            encoded = json.dumps(status, ensure_ascii=False, allow_nan=False)
            self.log.write(encoded + '\n')
            self.pub.publish(String(data=encoded))
            # Heartbeat is independent of the GUI and survives GUI restarts.
            if now >= next_heartbeat:
                self.atomic('latest.json', status)
                next_heartbeat = now + 0.5
            remaining = 1.0/self.hz - (time.monotonic()-started)
            if remaining > 0:
                time.sleep(remaining)

    def close(self):
        if self._closed:
            return
        self._closed = True
        errors = []
        try:
            if self.mask_override:
                try:
                    self.mask_override.restore()
                except BaseException as exc:
                    errors.append(repr(exc))
                    rospy.logerr('Restore AD mask failed: %s', exc)
            for side, original in self.original_modes.items():
                if self.modes.get(side) == original:
                    continue
                try:
                    self.sdk._addr_ref[0] = self.addresses[side]
                    self.sdk.config.set_pressure_value_type(original)
                    actual = self.sdk.config.get_pressure_value_type()
                    self.event('restore_mode', dict(side=side, expected=original, actual=actual))
                    if actual != original:
                        raise RuntimeError('Original output type readback differs')
                except BaseException as exc:
                    errors.append(repr(exc))
                    rospy.logerr('Restore pressure mode failed: %s', exc)
            if (self.mask_override and not errors and
                    self.mask_override.snapshot()['write_attempted']):
                try:
                    self._drain_restored_left()
                except BaseException as exc:
                    errors.append(repr(exc))
                    rospy.logerr('Drain restored pressure frames failed: %s', exc)
        finally:
            try:
                self.sdk.disconnect()
            except BaseException as exc:
                errors.append(repr(exc))
            try:
                self.event('closed', dict(pid=os.getpid(), capture_incomplete=bool(self.capture),
                                          restoration_errors=errors))
            finally:
                self.log.close()
                self.events.close()
        if errors:
            raise RuntimeError('Device restoration incomplete: ' + '; '.join(errors))

    def _drain_restored_left(self):
        self.sdk._addr_ref[0] = self.addresses['left']
        until = time.monotonic() + self.MODE_SETTLE_SEC
        reads = 0
        while time.monotonic() < until or reads < self.MODE_DISCARD_READS:
            self.sdk.pressure.read_all()
            reads += 1
            time.sleep(.04)
        self.event('restore_settled', dict(side='left', discarded_reads=reads))


if __name__ == '__main__':
    rospy.init_node('tactile_calibration')
    node = CalibrationNode()
    try:
        node.spin()
    finally:
        node.close()

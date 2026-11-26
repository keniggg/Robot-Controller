"""Generate opt-in call-site edits in the isolated candidate, never deploy."""
from pathlib import Path
import hashlib
import json

HERE=Path(__file__).resolve().parent
PKG=Path('src/alicia_flexible_grasp_supervisor')
VISION=PKG/'src/alicia_flexible_grasp/vision'


def replace(text,old,new,n=1):
    assert text.count(old)==n,(old[:100],text.count(old),n)
    return text.replace(old,new)


def put(rel,text):
    (HERE/'candidate_ws'/rel).write_text(text)


def main():
    raise RuntimeError('historical entrypoint disabled; use guarded post-relocation regression only')
    baseline=HERE/'production_baseline'
    p=VISION/'realsense_manager.py';s=(baseline/p).read_text()
    s=replace(s,'        encoder_active = active\n','        encoder_active = active\n'
        "        passive = getattr(self, '_passive_encoder_evidence', None)\n"
        '        if passive is not None:\n            passive(active)\n')
    put(p,s)
    p=VISION/'regional_stationary_depth.py';s=(baseline/p).read_text()
    s=replace(s,"                    result = region['filter'].process(frame)",
        "                    result = self._passive_process(region, frame)")
    s=replace(s,'    def reset(self):\n','    def reset(self):\n        self._passive_notice(\'regional_reset\')\n')
    s+='''
    def _passive_notice(self, method, *args):
        observer = getattr(self, '_passive_observer', None)
        if observer is None:
            return
        try:
            getattr(observer, method)(getattr(self, '_passive_read_id', None), *args)
        except BaseException as exc:
            try: observer.observation_failed(method, str(exc))
            except BaseException: pass

    def _passive_process(self, region, frame):
        name = 'regional_temporal_process:' + region['name']
        self._passive_notice('stage', name, 'enter')
        try:
            result = region['filter'].process(frame)
        except BaseException as exc:
            self._passive_notice('stage', name, 'error', type(exc).__name__+': '+str(exc), id(exc))
            raise
        self._passive_notice('stage', name, 'complete')
        return result
'''
    put(p,s)
    p=VISION/'latest_rgbd_publication.py';s=(baseline/p).read_text()
    s=replace(s,'    upstream_error: object = None\n','    upstream_error: object = None\n    passive_read_id: object = None\n')
    s=replace(s,'                  host_read_completed_stamp_ns, maximum_bytes, upstream=None):',
        '                  host_read_completed_stamp_ns, maximum_bytes, upstream=None, passive_read_id=None):')
    s=replace(s,'return cls(owned_color, owned_depth, completed, int(stamp), owned_upstream, upstream_error)',
        'return cls(owned_color, owned_depth, completed, int(stamp), owned_upstream, upstream_error, passive_read_id)')
    s=replace(s,"                 thread_name='latest-rgbd-publication'):",
        "                 thread_name='latest-rgbd-publication', passive_observer=None):")
    s=replace(s,'        self._publish = publish\n','        self._publish = publish\n        self._passive_observer = passive_observer\n        self._passive_input = threading.local() if passive_observer is not None else None\n')
    s=replace(s,'               host_read_completed_stamp_ns, upstream=None):',
        '               host_read_completed_stamp_ns, upstream=None, passive_read_id=None):\n'
        '        if self._passive_input is not None:\n            self._passive_input.read_id = passive_read_id')
    for counter in ['rejected_after_failure','rejected_after_close','rejected_busy','rejected_generation_change']:
        old="self._counts['%s'] += 1"%counter
        lines=s.splitlines(True);matches=[i for i,l in enumerate(lines) if old in l];assert len(matches)==1
        i=matches[0];indent=lines[i][:len(lines[i])-len(lines[i].lstrip())]
        lines.insert(i+1,indent+"self._passive_notice('%s')\n"%counter);s=''.join(lines)
    s=replace(s,'                                                 self.maximum_snapshot_bytes)\n',
        '                                                 self.maximum_snapshot_bytes, passive_read_id=passive_read_id)\n')
    s=replace(s,'                                                 self.maximum_snapshot_bytes, upstream=upstream)\n',
        '                                                 self.maximum_snapshot_bytes, upstream=upstream, passive_read_id=passive_read_id)\n')
    s=replace(s,"                if self._pending is not None:\n                    self._counts['replaced_pending'] += 1",
        "                if self._pending is not None:\n                    self._passive_notice('replaced_pending', self._pending[0])\n                    self._counts['replaced_pending'] += 1")
    s=replace(s,"            cleared = int(self._pending is not None)\n            self._pending = None",
        "            cleared = int(self._pending is not None)\n            if self._pending is not None:\n                self._passive_notice('dropped_discarded', self._pending[0])\n            self._pending = None")
    s=replace(s,"        if self._pending is not None:\n            self._pending = None\n            self._counts['dropped_on_failure'] += 1",
        "        if self._pending is not None:\n            self._passive_notice('dropped_on_failure', self._pending[0])\n            self._pending = None\n            self._counts['dropped_on_failure'] += 1")
    s=replace(s,'            try:\n                self._publish(snapshot)',
        "            try:\n                self._passive_notice('publish_begin', snapshot)\n                self._publish(snapshot)")
    s=replace(s,"                if failure is None:\n                    self._counts['published'] += 1",
        "                if failure is None:\n                    self._passive_notice('publish_complete', snapshot)\n                    self._counts['published'] += 1")
    s=replace(s,"                else:\n                    self._counts['publish_failures'] += 1",
        "                else:\n                    self._passive_notice('publish_failed', snapshot, error=str(failure))\n                    self._counts['publish_failures'] += 1")
    s=replace(s,"                self._counts['dropped_invalid_clock'] += 1",
        "                self._passive_notice('dropped_invalid_clock', snapshot)\n                self._counts['dropped_invalid_clock'] += 1")
    s=replace(s,'            self._counts[reason] += 1',"            self._passive_notice(reason, snapshot)\n            self._counts[reason] += 1")
    s=replace(s,"            if self._pending is not None:\n                self._pending = None\n                self._counts['dropped_on_close'] += 1",
        "            if self._pending is not None:\n                self._passive_notice('dropped_on_close', self._pending[0])\n                self._pending = None\n                self._counts['dropped_on_close'] += 1")
    s+='''
    def _passive_notice(self, event, snapshot=None, **fields):
        observer = getattr(self, '_passive_observer', None)
        if observer is None:
            return
        try:
            read_id = getattr(self._passive_input, 'read_id', None)
            observer.publication(event, snapshot=snapshot, read_id=read_id, **fields)
        except BaseException as exc:
            try: observer.observation_failed('publication', str(exc))
            except BaseException: pass
'''
    put(p,s)
    p=PKG/'scripts/camera_node.py';s=(baseline/p).read_text()
    s=replace(s,"        self.cfg = copy.deepcopy(rospy.get_param('/camera', {}))\n",
        "        self.cfg = copy.deepcopy(rospy.get_param('/camera', {}))\n"
        '        self._passive_observer = None\n        self._passive_context_subscribers = []\n'
        "        passive_cfg = self.cfg.get('passive_recording', {})\n"
        "        if isinstance(passive_cfg, dict) and passive_cfg.get('enabled') is True:\n"
        '            try:\n                from alicia_flexible_grasp.vision.passive_bootstrap import create_runtime\n'
        "                self._passive_observer = create_runtime(self.cfg['passive_recording'], self.cfg, rospy)\n"
        "            except Exception as exc:\n                rospy.logwarn('Passive recording unavailable; camera behavior preserved: %s', str(exc))\n")
    s=replace(s,"lambda msg: self._stationary_window.observe('sdk', msg)","lambda msg: self._observe_stationary('sdk', msg)")
    s=replace(s,"lambda msg: self._stationary_window.observe('accepted', msg)","lambda msg: self._observe_stationary('accepted', msg)")
    s=replace(s,'        self._camera_started = False\n        self._start_camera_or_defer(simulate)',
        '        self._setup_passive_context()\n        self._camera_started = False\n        self._start_camera_or_defer(simulate)')
    s=replace(s,'        return RealSenseManager(**camera_args)',
        "        if getattr(self, '_passive_observer', None) is not None:\n"
        '            from alicia_flexible_grasp.vision.passive_owner import make_manager\n'
        '            return make_manager(camera_args, self._passive_observer)\n        return RealSenseManager(**camera_args)')
    s=replace(s,'                    self._publish_snapshot, monotonic=self._monotonic)',
        '                    self._publish_snapshot, monotonic=self._monotonic,\n'
        "                    passive_observer=getattr(self, '_passive_observer', None))")
    s=replace(s,'        self.cfg = copy.deepcopy(current)\n','        self.cfg = copy.deepcopy(current)\n        self._passive_notice(\'bind_configuration\', self.cfg)\n')
    s=replace(s,'        pub.publish(msg)\n',
        "        component = 'rgb' if pub is self.pub_color else 'depth_processed' if pub is self.pub_depth else 'preview_or_aux'\n"
        "        self._passive_notice('publication_component', component, 'begin', stamp.to_nsec())\n"
        '        try:\n            pub.publish(msg)\n'
        '        except BaseException as exc:\n'
        "            self._passive_notice('publication_component', component, 'error', stamp.to_nsec(), str(exc))\n            raise\n"
        "        self._passive_notice('publication_component', component, 'complete', stamp.to_nsec())\n")
    s=replace(s,'            cycle_started = self._diagnostic_clock()\n',
        "            self._passive_notice('poll', self.cam)\n            cycle_started = self._diagnostic_clock()\n")
    s=replace(s,'                read_camera.capture_upstream_enabled = self._upstream_requested()',
        "                read_camera.capture_upstream_enabled = self._upstream_requested() or bool(getattr(getattr(self, '_passive_observer', None), 'active', False))")
    s=replace(s,'                if read_completed_stamp is not None:\n                    self._remember_successful_read',
        "                if read_completed_stamp is not None:\n                    self._passive_notice('complete_pair', read_camera, color, depth, read_completed_stamp.to_nsec(), read_completed_monotonic, self.cfg)\n                    self._remember_successful_read")
    s=replace(s,"            except Exception as exc:\n                self._report_slow_cycle(cycle_started, timings, 'read_or_sync_error')",
        "            except Exception as exc:\n                self._passive_notice('request_stop', 'camera_read_or_sync_exception')\n                self._report_slow_cycle(cycle_started, timings, 'read_or_sync_error')")
    s=replace(s,'            if not self._publication_is_due():\n',
        "            if not self._publication_is_due():\n                self._passive_notice('publication', 'publication_not_due', read_id=getattr(read_camera, '_passive_read_id', None))\n")
    s=replace(s,'                upstream = self._upstream_for_publication(read_camera)\n',
        "                upstream = self._upstream_for_publication(read_camera)\n                passive_args = {}\n                if getattr(self, '_passive_observer', None) is not None:\n                    passive_args['passive_read_id'] = getattr(read_camera, '_passive_read_id', None)\n")
    s=replace(s,'                        color, depth, read_completed_monotonic, read_completed_stamp.to_nsec())',
        '                        color, depth, read_completed_monotonic, read_completed_stamp.to_nsec(), **passive_args)')
    s=replace(s,'                        color, depth, read_completed_monotonic, read_completed_stamp.to_nsec(), upstream=upstream)',
        '                        color, depth, read_completed_monotonic, read_completed_stamp.to_nsec(), upstream=upstream, **passive_args)')
    # Add methods to the class immediately before the module main function.
    methods='''
    def _passive_notice(self, method, *args, **kwargs):
        observer = getattr(self, '_passive_observer', None)
        if observer is None:
            return None
        try:
            return getattr(observer, method)(*args, **kwargs)
        except BaseException as exc:
            try: observer.observation_failed(method, str(exc))
            except BaseException: pass
            return None

    def _observe_stationary(self, kind, message):
        try:
            return self._stationary_window.observe(kind, message)
        finally:
            self._passive_notice('context', 'sdk_command' if kind == 'sdk' else 'accepted_feedback', message)

    def _setup_passive_context(self):
        if getattr(self, '_passive_observer', None) is None:
            return
        try:
            from tf2_msgs.msg import TFMessage
            for topic, kind in [('/tf','tf'),('/tf_static','tf_static')]:
                self._passive_context_subscribers.append(rospy.Subscriber(topic, TFMessage,
                    lambda msg, k=kind: self._passive_notice('context', k, msg), queue_size=50))
            if self._stationary_window is None:
                for topic, kind in [('/alicia_d/sdk_command','sdk_command'),('/alicia_d/accepted_joint_states','accepted_feedback')]:
                    self._passive_context_subscribers.append(rospy.Subscriber(topic, JointState,
                        lambda msg, k=kind: self._passive_notice('context', k, msg), queue_size=50))
        except Exception as exc:
            self._passive_notice('observation_failed', 'context_subscription', str(exc))

'''
    s=replace(s,'def main():\n',methods+'def main():\n')
    put(p,s)
    print(json.dumps({'candidate_only':True,'modified_production_files':4,'default_enabled':False}))


if __name__=='__main__':main()

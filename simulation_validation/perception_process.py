"""Run the original perception node in a separate isolated Python process.

Anonymous pipes carry serialized ROS messages and parent-owned parameters and
physics time. The child has no world model, actuator, service or network client.
Production monotonic deadlines are real wall deadlines in both processes.
"""
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import traceback

from .evidence import write_new, reference
from .node_pipe import OrderedWriter, read_frame, message_class, description
from .transport import UnavailableBoundary


class PerceptionProcess:
    def __init__(self, bus, output, initial_target_policy='original',rgb_search_policy='original'):
        if initial_target_policy not in ('original','unique_interior'):raise ValueError('unknown initial target policy')
        if rgb_search_policy not in ('original','same_frame_measured_prism'):raise ValueError('unknown RGB search policy')
        self.bus=bus; self.output=Path(output); self.output.mkdir()
        self.failure=None; self.closed=False; self.received=0; self.publishers={}
        self.ready=threading.Event(); self.last_wire_sequence=0
        self.subscriptions=[]; self.max_receive_delay_ns=0
        config=self.output/'configuration.json'
        write_new(config, dict(parameters_tree=bus.get_param('/'), epoch_ns=bus.now_ns,
                              original_source=reference(Path('src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py')),
                              input_scope='serialized subscribed ROS messages only; no world truth',
                              initial_target_policy=initial_target_policy,
                              rgb_search_policy=rgb_search_policy,
                              task_clock_binding=getattr(bus,'task_clock_binding',None),
                              safety_gates_changed=False, hardware_connected=False))
        self.stderr=(self.output/'stderr.log').open('xb')
        self.process=subprocess.Popen([sys.executable,'-B','-s','-m',__name__,str(config)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.stderr,
            close_fds=True, bufsize=0)
        self.writer=OrderedWriter(self.process.stdin)
        self.reader=threading.Thread(target=self._read, name='isolated-perception-pipe-reader', daemon=True)
        self.reader.start()
        if not self.ready.wait(15.):
            self.close()
            raise RuntimeError('PERCEPTION_PROCESS_STARTUP_TIMEOUT')
        try:self.check()
        except BaseException:
            self.close();raise
        # This hook mirrors actual source-owned runtime writes, in pipe order.
        # Initial static parameters have already been copied exactly above.
        original=bus.set_recorded_parameter
        self.original_set_parameter=original
        def set_parameter(name,value):
            original(name,value)
            self.send(dict(kind='parameter',name=name,value=value))
        self.parameter_hook=set_parameter
        bus.set_recorded_parameter=set_parameter

    def send(self, header, payload=b''):
        self.check()
        self.writer.send(dict(header, parent_source_ns=self.bus.now_ns,
                              sent_monotonic_ns=time.monotonic_ns()), payload)

    def advance(self):
        self.send(dict(kind='clock'))

    def _read(self):
        try:
            while True:
                row,raw=read_frame(self.process.stdout)
                if row['wire_sequence'] != self.last_wire_sequence+1:
                    raise ValueError('perception child pipe sequence gap')
                self.last_wire_sequence=row['wire_sequence']
                self.max_receive_delay_ns=max(self.max_receive_delay_ns,time.monotonic_ns()-row['sent_monotonic_ns'])
                if row['kind']=='ready':
                    if self.ready.is_set():raise ValueError('duplicate perception registration')
                    with self.bus.node('/unknown_tabletop_perception'):
                        for entry in row['publishers']:
                            cls=message_class(entry)
                            self.publishers[entry['topic']]=(cls,self.bus.publisher(entry['topic'],cls,latch=entry['latch']))
                    for entry in row['subscribers']:
                        cls=message_class(entry);topic=entry['topic']
                        def forward(msg,topic=topic,cls=cls):
                            stream=io.BytesIO();msg.serialize(stream)
                            caller=(getattr(msg,'_connection_header',None) or {}).get('callerid')
                            self.send(dict(kind='message',topic=topic,callerid=caller,**description(cls)),stream.getvalue())
                        self.subscriptions.append(self.bus.subscriber(topic,cls,forward))
                    self.ready.set()
                elif row['kind']=='publication':
                    cls,pub=self.publishers[row['topic']]
                    if description(cls) != {k:row[k] for k in ('type','md5sum')}:
                        raise ValueError('perception publication type changed')
                    pub.publish(cls().deserialize(raw));self.received+=1
                elif row['kind']=='failure':
                    raise RuntimeError('PERCEPTION_CHILD_FAILED: '+row['error'])
                elif row['kind']=='stopped':
                    if not self.closed:raise RuntimeError('unexpected perception child stop')
                    return
                else:raise ValueError('unknown perception child message')
        except BaseException as exc:
            if not self.closed:
                self.failure=dict(error=repr(exc),traceback=traceback.format_exc())
            self.ready.set()

    def check(self):
        if self.failure or self.writer.failure or self.process.poll() is not None:
            raise UnavailableBoundary('ISOLATED_PERCEPTION_PROCESS_FAILED: '+str(
                self.failure or self.writer.failure or self.process.returncode))

    def close(self):
        if self.closed:return
        self.closed=True; shutdown_error=None
        for sub in self.subscriptions:sub.unregister()
        if hasattr(self,'original_set_parameter'):
            self.bus.set_recorded_parameter=self.original_set_parameter
        try:
            if self.process.poll() is None:
                self.writer.send(dict(kind='stop',parent_source_ns=self.bus.now_ns,
                                      sent_monotonic_ns=time.monotonic_ns()))
                self.writer.close()
                self.process.wait(timeout=6.)
        except BaseException as exc:
            shutdown_error=repr(exc)
            if self.process.poll() is None:self.process.kill();self.process.wait()
        finally:
            self.reader.join(2.)
            self.process.stdin.close();self.process.stdout.close();self.stderr.close()
            write_new(self.output/'parent_results.json',dict(returncode=self.process.returncode,
                publications=self.received,received_wire_frames=self.last_wire_sequence,
                max_receive_delay_sec=self.max_receive_delay_ns/1e9,
                writer=self.writer.metrics(),failure=self.failure,shutdown_error=shutdown_error,
                network_connected=False,hardware_connected=False))


def child_main(config):
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    from .async_transport import AsyncTransport
    from .replay import original_module
    import cv2
    config=Path(config);settings=json.loads(config.read_bytes())
    writer=OrderedWriter(sys.stdout.buffer)
    # Source diagnostic prints must never corrupt the framed pipe.
    sys.stdout=sys.stderr
    clock_options={}
    if settings.get('task_clock_binding') is not None:
        clock_options=dict(task_clock_binding=settings['task_clock_binding'],
                           task_clock_output=config.parent/'task_clock')
    bus=AsyncTransport({},settings['epoch_ns'],**clock_options);bus.parameters=settings['parameters_tree'];bus.install()
    pubs={};subs={};pending=[];announced=False;last_wire=0;received=0;max_delay=0;failure=None;capture=None;rgb_capture=None
    rgb_crop_restore=None;arrival_capture=None;arrival_summary=None
    perception_candidate_fields={}
    def send(row,payload=b''):
        writer.send(dict(row,sent_monotonic_ns=time.monotonic_ns()),payload)
    base_pub=bus.publisher; base_sub=bus.subscriber
    def publisher(topic,cls,*args,**kw):
        topic=bus.resolve(topic);pubs[topic]=dict(topic=topic,latch=bool(kw.get('latch')),**description(cls))
        result=base_pub(topic,cls,*args,**kw)
        original=result.publish
        def publish(*values,**fields):
            message=values[0] if len(values)==1 and isinstance(values[0],cls) else cls(*values,**fields)
            stream=io.BytesIO();message.serialize(stream)
            row=dict(kind='publication',topic=topic,**description(cls));raw=stream.getvalue()
            original(message)
            if announced:send(row,raw)
            else:pending.append((row,raw))
            if capture is not None and topic=='/perception/unknown/detector_status':
                capture.save_failure(json.loads(message.data))
                if rgb_capture is not None:rgb_capture.save_failure(json.loads(message.data))
            if arrival_capture is not None:
                arrival_capture.observe_publication(topic,raw,{k:row[k] for k in ('type','md5sum')})
        result.publish=publish
        return result
    def subscriber(topic,cls,*args,**kw):
        subs[bus.resolve(topic)]=dict(topic=bus.resolve(topic),**description(cls))
        return base_sub(topic,cls,*args,**kw)
    bus.publisher=publisher;bus.subscriber=subscriber
    bus.rospy.Publisher=publisher;bus.rospy.Subscriber=subscriber
    try:
        with bus.node('/unknown_tabletop_perception'):
            if reference(settings['original_source']['path'])!=settings['original_source']:
                raise ValueError('original perception source changed')
            from .perception_candidate_selection import selected_candidate
            perception_candidate=selected_candidate(config.parent,settings['original_source'])
            effective_source=(perception_candidate.source if perception_candidate is not None else settings['original_source'])
            from .arrival_capture_selection import selected_capture
            arrival_capture=selected_capture(config.parent/'arrival_input_capture',effective_source)
            module=original_module('_simulation_original_unknown_tabletop_perception',effective_source['path'])
            if perception_candidate is not None:
                perception_candidate.verify_import(module)
                perception_candidate_fields=perception_candidate.runtime_fields()
            bus.bind_module_clocks()
            cv2.setNumThreads(1)
            selection_variant=None
            acquisition_roi_restore=None
            if settings.get('initial_target_policy','original')=='unique_interior':
                from .initial_target_selection import install
                selection_variant=install(module,config.parent/'initial_target_selection',lambda:bus.now_ns)
                from .initial_acquisition_roi import install as install_initial_roi
                acquisition_roi_restore=install_initial_roi(module,config.parent/'initial_acquisition_roi')
            if settings.get('rgb_search_policy','original')=='same_frame_measured_prism':
                from .current_rgb_crop import install as install_rgb_crop
                rgb_crop_restore=install_rgb_crop(module,config.parent/'current_rgb_crop')
            from .segmentation_capture import SegmentationCapture
            capture=SegmentationCapture(module,config.parent/'segmentation_failure',lambda:bus.now_ns,
                                        profile=True)
            rgb_capture=SegmentationCapture(module,config.parent/'rgb_refinement_failure',lambda:bus.now_ns,
                                            profile=True,function_name='refine_candidate')
            if arrival_capture is not None:arrival_capture.install(module)
            node=module.UnknownTabletopPerception()
        # tf2.Buffer registers its original read-only frame-graph diagnostic.
        # It stays child-local and is never exposed through a socket/HTTP.
        if set(bus.services)-{'/unknown_tabletop_perception/tf2_frames'}:
            raise ValueError('perception unexpectedly registered a service: '+str(sorted(bus.services)))
        import numpy as np
        write_new(config.parent/'runtime.json',dict(pid=os.getpid(),opencv_threads=cv2.getNumThreads(),
            numerical_libraries=dict(numpy_version=np.__version__,numpy_file=np.__file__,
                opencv_version=cv2.__version__,opencv_file=cv2.__file__),
            numerical_environment={k:os.environ.get(k) for k in (
                'OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS',
                'NUMPY_MADVISE_HUGEPAGE','MALLOC_ARENA_MAX')},
            subscribers=list(subs.values()),publishers=list(pubs.values()),
            child_local_diagnostic_services=sorted(bus.services),
            source=reference(effective_source['path']),
            **perception_candidate_fields,
            net_namespace=os.readlink('/proc/self/ns/net'),
            source_clock='parent real MuJoCo progression; no autonomous child clock advance',
            segmentation_input_capture='two exact source-call copies; persisted after original first loss; copy overhead measured',
            segmentation_profiling='bounded last-two-call CPU profiles and 64 GC events; diagnostic overhead included in original deadlines',
            rgb_refinement_capture='two exact original refine_candidate calls; input copies and profiles; overhead included in original deadlines',
            initial_target_policy=settings.get('initial_target_policy','original'),
            rgb_search_policy=settings.get('rgb_search_policy','original'),
            monotonic_clock=('same parent physical task clock' if clock_options else 'actual host monotonic'),
            transport_and_profiling_clock='actual host monotonic',hardware_connected=False,
            **(arrival_capture.runtime_fields() if arrival_capture is not None else {})))
        send(dict(kind='ready',publishers=list(pubs.values()),subscribers=list(subs.values())))
        announced=True
        for row,raw in pending:send(row,raw)
        bus.start_async()
        while True:
            row,raw=read_frame(sys.stdin.buffer)
            if row['wire_sequence']!=last_wire+1:raise ValueError('parent pipe sequence gap')
            last_wire=row['wire_sequence'];received+=1
            max_delay=max(max_delay,time.monotonic_ns()-row['sent_monotonic_ns'])
            # Physics and callback threads may enqueue at the same time. Only
            # the dedicated clock message advances source time; message header
            # stamps and original publisher provenance remain byte-exact.
            if row['kind']=='clock':bus.advance(row['parent_source_ns'])
            elif row['kind']=='parameter':bus.set_recorded_parameter(row['name'],row['value'])
            elif row['kind']=='message':
                expected=subs.get(row['topic'])
                if not expected or any(expected[k]!=row[k] for k in ('type','md5sum')):
                    raise ValueError('unexpected perception subscription input')
                cls=message_class(expected)
                with bus.lock:
                    if len(bus.pending)>=4096:raise RuntimeError('INPROCESS_MESSAGE_QUEUE_OVERFLOW')
                    bus.pending.append((row['topic'],cls,raw,row['callerid'],bus.now_ns))
            elif row['kind']=='stop':break
            else:raise ValueError('unknown parent message')
            if bus.background_failures:raise RuntimeError(str(bus.background_failures[0]))
    except BaseException as exc:
        failure=dict(error=repr(exc),traceback=traceback.format_exc())
        send(dict(kind='failure',error=str(failure)))
    finally:
        try:
            bus.close(restore=False)
            if capture is not None:capture.close()
            if rgb_capture is not None:rgb_capture.close()
            if rgb_crop_restore is not None:rgb_crop_restore()
            if 'acquisition_roi_restore' in locals() and acquisition_roi_restore is not None:acquisition_roi_restore()
            if 'selection_variant' in locals() and selection_variant is not None:selection_variant.close()
        finally:
            if arrival_capture is not None:arrival_summary=arrival_capture.close()
        write_new(config.parent/'child_results.json',dict(received_wire_frames=received,
            last_source_ns=bus.now_ns,maximum_receive_delay_sec=max_delay/1e9,
            callback_timings=bus.callback_timings,background_failures=bus.background_failures,
            logs=bus.logs,writer=writer.metrics(),failure=failure,
            source_timestamps_preserved=True,physical_steps=0,hardware_connected=False,
            **perception_candidate_fields,
            **(dict(arrival_input_capture=arrival_summary) if arrival_capture is not None else {})))
        send(dict(kind='stopped'));writer.close()
    return 1 if failure else 0


if __name__=='__main__':
    raise SystemExit(child_main(sys.argv[1]))

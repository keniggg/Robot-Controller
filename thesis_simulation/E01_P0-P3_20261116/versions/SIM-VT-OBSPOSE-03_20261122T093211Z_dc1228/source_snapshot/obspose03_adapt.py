"""Materialise the close-scoped observation adapter from sealed preparatory sources."""
from pathlib import Path
import sys
S=Path(__file__).resolve().parent
O=S.parents[1]/'SIM-VT-OBSPOSE-01_20261122T082246Z_bcd240'/'source_snapshot'
def sub(s,old,new):
    assert s.count(old)==1,old
    return s.replace(old,new)
h=(O/'obspose_worker_head.pyinc').read_text()
h=sub(h,"preflight=out.name=='preflight'","preflight=out.name.startswith('preflight_')")
h=sub(h,"cfg=json.loads((D/'plans/formal_contract.json').read_bytes())","""cfg_path=D/'plans'/('contract_'+out.name+'.json')
    cfg=json.loads(cfg_path.read_bytes())""")
h=sub(h,"original['robot_limits']==GUARD_LIMITS and selected['match']['geometric_pass'] and cfg['settled_geometric_pass'] and cfg['settled_native_pass']", """original['robot_limits']==GUARD_LIMITS and read('geometric')['passed'] and read('native')['passed'] and
         read('restored')['passed'] and cfg['source_group_id']==source['source_group_id'] and
         selected['A']['id']=='A-J10-J30-ROOT5' and selected['B']['id']=='B-OP-compromise-925-0'""")
h=sub(h,"len(indices)>=600", "len(indices)==667")
h=sub(h,"len(exposure_steps)==6", "len(exposure_steps)==10")
h=sub(h,"    required=design['reference_phase_order']", """    need(packet.shape[0]==cfg['exact_packet_rows'] and sha256_file(locked('packet'))==cfg['packet_sha256'],'OBSPOSE_PACKET_COUNT_IDENTITY')
    required=design['reference_phase_order']""")
(S/'obspose_worker_head.pyinc').write_text(h)
s=(O/'obspose_worker_tail.pyinc').read_text()
s=sub(s,"    sensor=None","    from formal_observation import FormalObservation\n    sensor=observer=None\n    stop_reason='initialisation'")
s=sub(s,"        need(read('preflight_pass')['status']=='PASS','OBSPOSE_PREFLIGHT_MISSING')","""        need(read('preflight_pass')['status']=='PASS' and read('preflight_isolation')['passed'],'OBSPOSE_PREFLIGHT_MISSING')
        token=read('token')
        need(token['run_id']==run_id and token['packet_sha256']==cfg['packet_sha256'] and
            token['source_group_id']==source['source_group_id'],'OBSPOSE_ONCE_TOKEN')
        write_new(out/'worker_dispatch_once.json',dict(run_id=run_id,monotonic_ns=time.monotonic_ns(),packet_sha256=cfg['packet_sha256']))
        observer=FormalObservation(pose_parent,out,run_id)
        stop_reason='executing registered two holds'""")
s=sub(s,"                frames.append(record);need(", """                frames.append(record)
                observer.receive(record,out/'vision')
                need(""")
s=sub(s,"        need(len(frames)==6,'OBSPOSE_SIX_EXPOSURES_REQUIRED')","""        need(len(frames)==10 and len(observer.rows)==10,'OBSPOSE_TEN_EXPOSURES_REQUIRED')
        stop_reason='completed registered two static holds'
        observer.close(stop_reason)
        sensor.close()""")
s=sub(s,"        write_new(out/'trial_receipt.json',dict(status='ABORTED'","        stop_reason=str(exc)\n        write_new(out/'trial_receipt.json',dict(status='ABORTED'")
s=sub(s,"        if sensor is not None:sensor.close()", """        try:
            if observer is not None:observer.close(stop_reason)
        finally:
            if sensor is not None:sensor.close()""")
(S/'obspose_worker_tail.pyinc').write_text(s)
# Sensors return read-only exposures. Detector/consumer instrumentation owns its separate publication log.
w=(O/'wrist_capture.py').read_text()
w=sub(w,"online_detector_called=False","detector_dispatch_at_capture=False,downstream_observer='predictions/calls.jsonl'")
(S/'wrist_capture.py').write_text(w)
sys.path.insert(0,str(S))
import build_obspose_worker
build_obspose_worker.main()


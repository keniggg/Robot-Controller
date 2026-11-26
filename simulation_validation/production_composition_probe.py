"""Construct the unchanged production graph on isolated process-local transport.

This probe supplies no object, plan, actuation acknowledgement or fake driver.
It verifies composition and real mode/reset handshakes, not grasp completion.
Only audit destinations and the operator's unknown/automatic selection differ
from the recorded configuration. External prediction is explicitly unavailable.
"""
import argparse
import json
import os
from pathlib import Path
import time
import traceback

from .evidence import reference,write_new,plain
from .inprocess_transport import InProcessTransport
from .replay import original_module
from .transport import UnavailableBoundary


SOURCES=(
    ('perception','unknown_tabletop_perception','UnknownTabletopPerception',
     'src/alicia_grasp_modes/scripts/unknown_tabletop_perception.py',{}),
    ('remote','mode_aware_remote_grasp6d','ModeAwareRemoteGrasp6DNode',
     'src/alicia_grasp_modes/scripts/mode_aware_remote_grasp6d.py',{}),
    ('task','mode_aware_grasp_task','ModeAwareGraspTaskNode',
     'src/alicia_grasp_modes/scripts/mode_aware_grasp_task.py',{'/grasp/start':'/grasp/internal_start'}),
    ('gateway','motion_gateway','MotionGateway',
     'src/alicia_flexible_grasp_supervisor/scripts/motion_gateway_node.py',{}),
    ('router','grasp_mode_router','ModeRouter',
     'src/alicia_grasp_modes/scripts/mode_router.py',{}),
)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--configuration-record',type=Path,required=True)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':raise RuntimeError('kernel isolation required')
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    params=json.loads(args.configuration_record.read_bytes())['parameters']
    delta={
        '/grasp_6d/remote/gate_audit_output_path':str(output/'planning_audit.json'),
        '/mujoco_digital_twin/audit_output_path':str(output/'execution_twin_audit.json'),
        '/gui/joint_direct_mode':False,
        '/grasp_mode_router/initial_mode':'unknown',
        '/grasp_mode_router/initial_strategy':'observe_return',
    }
    params.update(delta)
    epoch=time.time_ns()
    configuration=dict(schema=1,source_manifest=reference(os.environ['INTEGRATED_SOURCE_MANIFEST']),
        parameter_record=reference(args.configuration_record),process_local_delta=delta,
        epoch_ns=epoch,time_scope='bounded transport clock; no physics or sensor progression',
        safety_gate_overrides={},external_predictor_available=False,hardware_connected=False,
        nominal_camera_hardware_calibration_accepted=False,physical_steps=0)
    write_new(output/'configuration_criteria.json',configuration)
    bus=InProcessTransport(params,epoch).install()
    rows=[];nodes={};failure=None;stage='construct';blocked_http=[];started=time.monotonic()
    # Replace only the HTTP transport boundary. Failure is delivered to the
    # original health handler; no successful health or prediction is invented.
    from alicia_flexible_grasp.vision.remote_grasp6d_client import RemoteGrasp6DClient
    request_bytes=RemoteGrasp6DClient._request_bytes
    def unavailable(client,path,data):
        blocked_http.append(dict(path=path,clock_ns=bus.now_ns,request_data_present=data is not None))
        raise RuntimeError('SIMULATION_EXTERNAL_PREDICTOR_UNAVAILABLE')
    RemoteGrasp6DClient._request_bytes=unavailable
    try:
        for key,name,klass,path,remaps in SOURCES:
            stage='construct_'+key;begin=time.monotonic()
            with bus.node('/'+name,remaps):
                module=original_module('_simulation_original_'+name,path)
                bus.bind_module_clocks()
                nodes[key]=getattr(module,klass)()
            rows.append(dict(stage=stage,status='constructed',source=reference(Path(path)),
                             wall_sec=time.monotonic()-begin))
        stage='deliver_initial_publications';bus.drain()
        stage='original_mode_handshake';bus.advance(epoch+600_000_000);bus.drain()
        deadline=time.monotonic()+5.
        while nodes['router'].policy.switching and time.monotonic()<deadline:
            bus.drain();time.sleep(.01)
        bus.drain()
        policy=nodes['router'].policy
        rows.append(dict(stage=stage,accepting=policy.accepting,
            switching=policy.switching,selection=plain(policy.selection()),
            remote_ready=nodes['remote']._mode_ready,status=nodes['router'].last_status))
        stage='original_task_readiness'
        from alicia_flexible_grasp_supervisor.srv import StartGrasp
        response=bus.rospy.ServiceProxy('/grasp/start',StartGrasp)(True,'')
        rows.append(dict(stage=stage,success=response.success,message=response.message))
        if response.success:raise RuntimeError('unexpected start accepted without fresh sensors or plan')
    except (Exception,UnavailableBoundary) as exc:
        failure=dict(stage=stage,type=type(exc).__name__,message=str(exc),traceback=traceback.format_exc())
    finally:
        try:bus.close()
        except BaseException as exc:
            if failure is None:failure=dict(stage='shutdown',type=type(exc).__name__,message=str(exc))
        RemoteGrasp6DClient._request_bytes=request_bytes
    result=dict(schema=1,kind='production_graph_transport_composition',
        status='BLOCKED' if failure else 'COMPOSED_READINESS_REJECTED',failure=failure,
        stages=rows,service_names=sorted(bus.services),topic_names=sorted(bus.subscribers),
        service_calls=bus.calls,transport_rejections=blocked_http,
        logs=bus.logs,publication_count=bus.publication_count,
        publications=list(bus.publications),delayed_queue_remaining=len(bus.pending),
        hardware_connected=False,ros_master_connected=False,production_edited=False,
        real_mj_step_calls=0,full_task_trials=0,grasp_trials=0,success=None,
        wall_sec=time.monotonic()-started)
    write_new(output/'results.json',result)
    (output/'events.jsonl').write_text(''.join(json.dumps(row,ensure_ascii=False)+'\n' for row in rows))
    (output/'analysis_summary.md').write_text('生产节点在隔离进程内的实际组合与切换探测；没有物理推进或抓取。\n\n'
        +json.dumps(dict(status=result['status'],failure=failure,stages=rows),ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(status=result['status'],failure=failure,stages=rows),ensure_ascii=False))


if __name__=='__main__':main()

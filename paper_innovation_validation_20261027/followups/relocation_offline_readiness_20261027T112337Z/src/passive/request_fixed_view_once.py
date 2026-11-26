"""Future one-shot recording ticket only. No ROS import/connection or motion.

Does not enable/deploy hooks. Requires an already-enabled, matching camera
owner status and separately confirmed source-read budget. Pending exits early.
"""
import argparse
import json
from pathlib import Path
import re
import sys
import time
import uuid


def load_plan(path):
    plan=json.loads(Path(path).read_text())
    if plan.get('confirmation')!='confirmed' or plan.get('fixed_view_only') is not True:
        raise ValueError('budget/fixed view not confirmed; 30+150 never auto-confirmed')
    n=plan.get('source_read_attempts')
    if type(n) is not int or not 1<=n<=2000:raise ValueError('confirmed source_read_attempts required')
    if not 0<float(plan.get('max_duration_sec',0))<=600:raise ValueError('confirmed finite duration required')
    if plan.get('target_mode','unknown') not in ('unknown','carton') or plan.get('target_preset','high_accuracy') not in ('high_accuracy','saved_baseline'):
        raise ValueError('unsupported recording condition')
    return plan


def build_request(plan,status,session_name,allow_simulated=False):
    if not isinstance(session_name,str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,95}',session_name):
        raise ValueError('new safe scene name required')
    if status.get('schema')!='passive_owner_status_v2' or status.get('enabled') is not True:
        raise ValueError('matching passive producer is not enabled; no legacy fallback or automatic deployment')
    if status.get('source_kind')!='live_observer' and not allow_simulated:raise ValueError('simulation is not real capture')
    if status.get('recording_active') or status.get('stationary_gate') is not True:raise ValueError('owner busy or stationary evidence not ready')
    if not 0<=time.monotonic()-status.get('status_monotonic_sec',-1)<=2:raise ValueError('producer status stale')
    owner=status['owner']
    if owner.get('simulated') and not allow_simulated:raise ValueError('simulated owner cannot be requested as real')
    request=dict(plan,session_name=session_name,request_id=uuid.uuid4().hex,
        expected_camera_owner_id=owner['camera_owner_id'],expires_wall_sec=time.time()+5,
        no_motion_commands=True)
    return request


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--plan',type=Path,default=Path(__file__).with_name('fixed_view_plan.pending.json'))
    p.add_argument('--control-directory',type=Path)
    p.add_argument('--session-name')
    p.add_argument('--allow-recording-request',action='store_true')
    p.add_argument('--print-plan',action='store_true')
    args=p.parse_args(argv)
    if args.print_plan:print(args.plan.read_text());return 0
    ticket=None;request=None
    try:
        plan=load_plan(args.plan)
        if not args.allow_recording_request:raise ValueError('explicit later recording authorization required')
        if args.control_directory is None or args.session_name is None:raise ValueError('explicit existing control directory and new scene name required')
        raise ValueError('real camera recording tickets disabled in isolated offline copy')
        control=args.control_directory
        status=json.loads((control/'status.json').read_text())
        request=build_request(plan,status,args.session_name)
        ticket=control/('request_'+request['request_id']+'.json')
        with ticket.open('x',encoding='utf-8') as f:json.dump(request,f,ensure_ascii=False,indent=2)
        output=Path(status['output_root'])/args.session_name
        deadline=time.monotonic()+plan['max_duration_sec']+5
        while time.monotonic()<deadline:
            rejected=ticket.with_suffix('.rejected.json')
            if rejected.is_file():print(rejected.read_text());return 2
            if (output/'FAILED.json').is_file():print((output/'FAILED.json').read_text());return 2
            if (output/'SEALED.json').is_file():
                result=json.loads((output/'result.json').read_text())
                print(json.dumps(dict(output=str(output),result=result),ensure_ascii=False))
                return 0 if result.get('capture_accepted') else 2
            time.sleep(.05)
        stop=control/('stop_'+request['request_id']+'.json')
        with stop.open('x',encoding='utf-8') as f:json.dump(dict(request_id=request['request_id'],reason='requester_deadline'),f)
        print('STOP_REQUESTED_NO_VERIFIED_SEAL: no device reset/disable; blocked SDK waits may delay owner response',file=sys.stderr)
        return 2
    except (OSError,ValueError,TypeError,KeyError) as exc:
        if ticket is not None and ticket.exists():
            stop=args.control_directory/('stop_'+request['request_id']+'.json')
            if not stop.exists():
                with stop.open('x',encoding='utf-8') as f:json.dump(dict(request_id=request['request_id'],reason='requester_error'),f)
            print('STOP_REQUESTED_AFTER_TICKET: '+str(exc),file=sys.stderr);return 2
        print('NOT_STARTED: '+str(exc),file=sys.stderr);return 78


if __name__=='__main__':raise SystemExit(main())

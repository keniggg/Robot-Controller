"""Read-only observations of Windows CUDA completion; never controls that host."""
import argparse
import datetime
import json
from pathlib import Path
import time

from .evidence import checked_path, reference, write_new


def inspect(campaign):
    campaign=Path(campaign).resolve(strict=True)
    request=json.loads((campaign/'checkpoint/pause_request.json').read_bytes())
    if time.time()>=request['deadline_epoch_sec'] or (campaign/'checkpoint/PAUSED.json').exists():
        return dict(status='SKIPPED_USER_PAUSED',windows_codex_ui_observable=False)
    active=json.loads((campaign/'active_link.json').read_bytes())
    session_path=Path(active['session']).resolve(strict=True)
    if campaign not in session_path.parents:raise ValueError('foreign GPU session')
    session=json.loads(session_path.read_bytes());root=session_path.parent
    result=dict(schema=1,checked_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        session_id=session['session_id'],windows_codex_ui_observable=False,
        scope='actual registration, fixed evidence receipt and original-client roundtrip only')
    for key,name in [('worker','broker/worker_status.json'),('dispatch','registration_dispatch/results.json'),
                     ('watch','registration_dispatch/registration_watch.json'),('broker_result','broker/results.json')]:
        path=root/name
        result[key]=json.loads(path.read_bytes()) if path.is_file() else None
    result['qualification_evidence_files']=[reference(p) for p in sorted((root/'broker/cuda_qualification_evidence').glob('*.raw'))]
    result['worker_registered']=(root/'broker/worker_registration.json').is_file()
    result['roundtrip_passed']=bool(result['dispatch'] and result['dispatch'].get('status')=='ROUNDTRIP_PASSED')
    status=result.get('worker') or {}
    result['worker_fresh']=bool(status.get('status')=='ready' and status.get('session_id')==session['session_id']
        and 0<=time.monotonic_ns()-status.get('received_monotonic_ns',0)<6_000_000_000)
    result['status']=('COMMUNICATION_QUALIFIED' if result['roundtrip_passed'] else
        'REGISTERED_AWAITING_QUALIFICATION' if result['worker_registered'] else 'NOT_REGISTERED')
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--campaign',type=Path,required=True);p.add_argument('--save',action='store_true')
    args=p.parse_args();value=inspect(args.campaign)
    if args.save and value['status']!='SKIPPED_USER_PAUSED':
        from .isolation import _storage
        name=datetime.datetime.now(datetime.timezone.utc).strftime('check_%Y%m%dT%H%M%S')+'_'+str(time.monotonic_ns())+'.json'
        output=args.campaign/'status_checks'/name
        storage,binding=_storage(output,'ssd');write_new(output,value);storage.validate(output,expected=binding)
        value['saved_path']=str(output)
    print(json.dumps(value,ensure_ascii=False,indent=2))


if __name__=='__main__':main()

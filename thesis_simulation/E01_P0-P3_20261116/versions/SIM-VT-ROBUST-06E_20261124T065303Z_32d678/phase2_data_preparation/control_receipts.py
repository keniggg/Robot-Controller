"""Extract archived shadow E04 outputs separately from original contact-component STOP events."""
from pathlib import Path
import csv,gzip,hashlib,io,json
from contextlib import ExitStack
D=Path(__file__).resolve().parent;reg=json.loads((D/'group_registry.json').read_text())
def output(stack,name,header):
    dest=stack.enter_context((D/'observations'/name).open('wb'));stream=stack.enter_context(gzip.GzipFile(filename='',mode='wb',fileobj=dest,mtime=0))
    out=csv.writer(stack.enter_context(io.TextIOWrapper(stream,encoding='utf-8',newline='')))
    out.writerow(header.split());return out.writerow
src=[];stats=[]
with ExitStack() as stack:
    advise=output(stack,'advisory_only.csv.gz','run_id step sim_s observation_sample_id decision_used_ns r0_generated_ns e04_generated_ns r0_contact_state robot_valid robot_source_sim_s robot_delivery_sim_s commanded_opening_m feedback_opening_m e04_controller_mode e04_requested e04_proposed e04_permitted advisory_only')
    events=output(stack,'historical_stop_events.csv.gz','run_id event_id event step sim_s wall_ns scope sample_id')
    for g in reg:
        ver=D.parent.parent/g['version']; checks={s[66:]:s[:64] for s in (ver/'SHA256SUMS').read_text().splitlines()}; count={}
        for rel in ['raw/contact_attempt_001/tactile/r0_decisions.jsonl','raw/contact_attempt_001/decisions/stop_receipts.jsonl']:
            dig=hashlib.sha256();total=0
            with (ver/rel).open('rb') as f:
                for i,line in enumerate(f):
                    total+=1;dig.update(line);x=json.loads(line)
                    if 'advice' in x:
                        a=x['advice'];c=x['clock'];s=x['legal_input'];r=x['input']['robot'];assert x['e04_advisory_only']
                        advise([x['run_id'],c['decision_step'],c['decision_time_s'],s.get('sample_id'),x['decision_used_monotonic_ns'],c.get('r0_produced_monotonic_ns'),c.get('e04_produced_monotonic_ns'),s.get('contact_state'),r.get('valid'),r.get('source_time_s'),r.get('delivery_time_s'),r.get('commanded_gap_m'),r.get('opening_m'),a.get('controller_mode'),a.get('requested_action'),a.get('proposed_action'),a.get('action_permitted'),x['e04_advisory_only']])
                    else:
                        events([x['run_id'],i,x['event'],x['source_step'],x['simulation_time_s'],x['wall_ns'],x.get('scope'),x.get('tactile_sample_id')])
            assert dig.hexdigest()==checks[rel]
            src.append({'version':ver.name,'file':rel,'sha256':dig.hexdigest()});count[rel]=total
        stats.append({'version':ver.name,'counts':count})
(D/'control_records.json').write_text(json.dumps({'rows':stats,'sources':src,'historical_intervention':'CARTON_FIRST_CONTACT_INSPECTION_V1 only; neither original component guards nor shadow E04 represent assigned C0–C4 trials'},indent=2)+'\n')

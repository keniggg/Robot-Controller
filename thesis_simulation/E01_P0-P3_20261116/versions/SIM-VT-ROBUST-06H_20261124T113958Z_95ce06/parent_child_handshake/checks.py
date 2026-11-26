import json
import struct
import sys
from pathlib import Path
from persistent_ledger.store import encode, sha, need
from parent_child_handshake.wire import exact_expiry

ROOT = Path(__file__).resolve().parents[1]
G = ROOT.parent / 'SIM-VT-ROBUST-06G_20261124T103641Z_0bd430'
sys.path.append(str(G))
from authorization.ticket import verify
from post_step_audit.check import fcl_report, check_successor

TEST = 'SIM-VT-ROBUST-06H/TEST_SIGNING/v1'
PROD = 'SIM-VT-ROBUST-06H/PRODUCTION_AUTHORIZATION/v1'
FREEZE = ROOT / 'inputs/freeze.json'


def frozen():
    raw = FREEZE.read_bytes()
    need(sha(raw) == '5848e7b02202d76f9d3acd95696a55d009919b4c9067abcab8f8a631e8d90833','FREEZE_DIGEST')
    return json.loads(raw)


def check_ticket(context, t):
    import time
    need(context['mode'] in ('SOFTWARE_SUBSTITUTE','NATIVE'), 'WRONG_DOMAIN')
    domain = TEST if context['mode']=='SOFTWARE_SUBSTITUTE' else PROD
    verify(t, bytes.fromhex(context['issuer_public_hex']), domain, context['trial_id'], frozen()['identities'],
           context['bundle_hash'], time.time_ns())
    return sha(encode(t))


def fcl_hash(rows):
    return sha(struct.pack('<85d', *(r['distance_m'] for r in rows)))


def check_prepared(p, ctx, ticket, pid, parent, now, realtime, startup, freeze):
    need(p['type']=='PREPARED' and p['protocol']=='06H-v1', 'UNEXPECTED_PREPARE')
    need((p['child_pid'],p['parent_pid'])==(pid,parent), 'PREPARED_PID')
    need(p['trial_id']==ctx['trial_id'] and p['nonce']==ticket['claims']['nonce'], 'PREPARED_ID')
    need(p['ticket_sha256']==check_ticket(ctx,ticket), 'PREPARED_TICKET')
    need(p['identities']==freeze['identities'] and p['environment']==freeze['float_env'], 'PREPARED_IDENTITY_OR_FP')
    need(p['reference']==freeze['reference'] and p['state_sha256']==freeze['source_id'], 'PREPARED_STATE')
    expected = dict(owner=True, stop=False, queue=0, entries=0, returns=0)
    need(encode(p['executor'])==encode(expected) and type(p['budget']) is int and p['budget']==1, 'PREPARED_EXECUTOR')
    need(startup<=p['prepared_ns']<=now<p['deadline_mono_ns'] and
         p['deadline_mono_ns']==p['prepared_ns']+350000000, 'PREPARED_CLOCK')
    need(ticket['claims']['expires_at_ns']==p['expires_at_ns'], 'PREPARED_EXPIRY')
    exact_expiry(p['expires_at_ns'], realtime)
    rows=p['fcl_rows']
    fcl_report(dict(state_sha256=p['state_sha256'],pairs=rows),p['state_sha256'],freeze,True)
    need([(r['i'],r['j']) for r in rows]==[(r['i'],r['j']) for r in freeze['pairs']] and
         fcl_hash(rows)==p['fcl_sha256'], 'PREPARED_FCL_ORDER_OR_DIGEST')


def post_packet(plant, freeze, before, rows):
    after=plant.snapshot()
    postrows=plant.fcl()['pairs']
    need(plant.snapshot()==after, 'POST_PRIMARY_CHANGED')
    result=check_successor(freeze,before,after)
    need(result['passed'], 'POST_SUCCESSOR:'+str(result['errors']))
    fcl_report(dict(state_sha256=sha(after),pairs=postrows),sha(after),freeze)
    return dict(pre_hex=before.hex(),post_hex=after.hex(),pre_fcl=rows,post_fcl=postrows,
                identities=freeze['identities'],reference=freeze['reference'],stop_latched=plant.stop_latched(),
                queue_depth=plant.queue_depth(),calls_entered=plant.call_counts()[0],calls_returned=plant.call_counts()[1])

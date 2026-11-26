"""Four separate phases: plan checks, authorization, binding, measurement.
No device imports. Research-quality thresholds never gate the first measurement.
"""
from dataclasses import dataclass
from pathlib import Path
import hashlib,json,math,os,time
ROOT=Path(__file__).resolve().parents[1]
PICTURE=Path('/home/zhuyupei/alicia_wa_full/picture/rgbd_upstream_sessions')
def canonical(x):return json.dumps(x,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
def sha(b):return hashlib.sha256(b).hexdigest()
def source_digest():
    rows=[(str(p.relative_to(ROOT)),sha(p.read_bytes())) for p in sorted((ROOT/'src').rglob('*.py'))]
    return sha(canonical(rows))
def positive(x):return type(x) in (int,float) and math.isfinite(x) and x>0
def path_without_alias(path):
    p=Path(path).absolute()
    if '..' in p.parts or any(q.is_symlink() for q in (p,)+tuple(p.parents)):raise ValueError('path alias/traversal forbidden')
    return p
@dataclass(frozen=True)
class Limits:
    source_read_attempts:int
    admission_sec:float
    inflight_sec:float
    drain_sec:float
    queue_items:int=128
    queue_bytes:int=64*1024*1024
    event_bytes:int=24*1024*1024
    def check(self):
        if type(self.source_read_attempts)!=int or not 1<=self.source_read_attempts<=2000:raise ValueError('source budget outside inherited 1..2000')
        if not positive(self.admission_sec) or self.admission_sec>600:raise ValueError('admission budget outside inherited >0..600')
        for v in (self.inflight_sec,self.drain_sec):
            if not positive(v) or v>600:raise ValueError('explicit bounded inflight/drain seconds required')
        for v in (self.queue_items,self.queue_bytes,self.event_bytes):
            if type(v)!=int or v<=0:raise ValueError('explicit positive writer capacity required')
        if self.queue_items>4096 or self.event_bytes>64*1024*1024 or not self.event_bytes<=self.queue_bytes<=256*1024*1024:
            raise ValueError('recorder allocation safety bound exceeded')
        return self
@dataclass(frozen=True)
class Permit:
    origin:str
    authorization_id:str
    owner_token:str
    configuration_sha256:str
    output:str
    source_sha256:str
    limits:Limits
    clock_epoch:str
    def verify(self):
        self.limits.check()
        if self.origin not in ('live_observer','synthetic_fixture'):raise ValueError('origin must be explicit')
        if self.source_sha256!=source_digest():raise ValueError('authorized code SHA differs')
        p=path_without_alias(self.output)
        root=PICTURE if self.origin=='live_observer' else ROOT/'runs'
        if root not in p.parents:raise ValueError('output outside authorized origin root')
        if p.exists():raise ValueError('output already exists; one-shot session cannot replay')
        if not p.parent.is_dir():raise ValueError('explicit output parent must exist')
        for v in (self.authorization_id,self.owner_token,self.configuration_sha256,self.clock_epoch):
            if not isinstance(v,str) or not v:raise ValueError('binding identity absent')
        return self
def authorize_live(config,approval):
    """Consumes an externally supplied approval; never generates or confirms it."""
    if config.get('enabled') is not True:raise PermissionError('real measurement disabled by default')
    if approval.get('status')!='approved_once' or approval.get('scope')!='independent_research_fixed_view_measurement':
        raise PermissionError('separate explicit one-shot operator approval required')
    if approval.get('motion_authorized') is not False or approval.get('production_owner_allowed') is not False:
        raise PermissionError('motion and formal production owner are outside scope')
    if not positive(approval.get('expires_unix_sec')) or time.time()>=approval['expires_unix_sec']:raise PermissionError('approval expired')
    if approval.get('plan_sha256')!=sha(canonical(config)):raise PermissionError('approval does not bind exact config')
    if config.get('source_kind')!='live_observer':raise PermissionError('no automatic simulation fallback')
    limit=Limits(**approval['limits']).check()
    return Permit('live_observer',approval['authorization_id'],approval['owner_token'],approval['configuration_sha256'],approval['output'],approval['source_sha256'],limit,approval['clock_epoch']).verify()
def offline_test_permit(owner_token,configuration,output,limits,clock_epoch='SYNTHETIC_clock_epoch'):
    import offline_guard
    if not offline_guard.is_active():raise PermissionError('offline capability requires active external-access guard')
    return Permit('synthetic_fixture','SYNTHETIC_TEST_ONLY_NOT_OPERATOR_APPROVAL',owner_token,sha(canonical(configuration)),str(output),source_digest(),limits,clock_epoch).verify()
def check_plan(config):
    problems=[]
    if config.get('purpose')!='record_integrity_latency_loss_only':problems.append('purpose must be measurement only')
    if config.get('source_kind')!='live_observer':problems.append('real branch must declare live_observer')
    return dict(structurally_valid=not problems,problems=problems,real_enabled=config.get('enabled') is True,
        operator_approval_required=True,requires_actual_owner_binding=True,
        measurement_can_start_after_authorization_and_binding=True,
        postflight_only=['future_window_coverage','measured_latency_and_loss','research_tf_age_gap_uncertainty_budgets'],
        no_confirmed_ticket_generated=True)

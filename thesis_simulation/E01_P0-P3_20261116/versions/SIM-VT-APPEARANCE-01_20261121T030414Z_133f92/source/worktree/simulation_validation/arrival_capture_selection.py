"""Explicit isolated arrival recorder selection; no algorithm/clock authority."""
import importlib,json,os
from pathlib import Path
from .evidence import checked_path,reference

MANIFEST_KEY='arrival_input_capture_record'
KIND='isolated_arrival_input_capture_record'
POLICY='read_only_arrival_freeze_capture_v1'
SOURCE_NAMES=('arrival_input_capture.py','arrival_capture_selection.py','perception_process.py')
SOURCE_DIRECTORY=Path(__file__).resolve().parent
OUTPUT_NAME='arrival_input_capture'

def need(ok,message):
    if not ok:raise ValueError(message)

def exact_ref(value):
    need(isinstance(value,dict) and set(value)=={'path','sha256'},'exact arrival source reference required')
    p=Path(value['path'])
    need(p.is_absolute() and p.resolve(strict=True)==p and p.is_file(),'canonical arrival reference required')
    return checked_path(value)

def record_for_current_runtime(storage_binding,original_source):
    """Host preparation only: return data, with no installation/output writes."""
    exact_ref(original_source)
    return dict(schema=1,kind=KIND,policy=POLICY,enabled=True,
        source_files={str(SOURCE_DIRECTORY/n):reference(SOURCE_DIRECTORY/n)['sha256'] for n in SOURCE_NAMES},
        original_source=dict(original_source),storage_binding=dict(storage_binding),output_subdirectory=OUTPUT_NAME,
        observer_close_wait_budget_sec=2.,entire_close_wall_upper_bound_claimed=False,
        algorithm_or_clock_or_deadline_changed=False,production_files_modified=False,
        hardware_connected=False,motion_authorized=False)

def selected_capture(output,original_source):
    name=os.environ.get('INTEGRATED_SOURCE_MANIFEST')
    if name is None:return None
    manifest_path=Path(name)
    need(manifest_path.is_absolute() and manifest_path.resolve(strict=True)==manifest_path
        and manifest_path.stat().st_size<=16*1024**2,'canonical bounded arrival manifest required')
    manifest=json.loads(manifest_path.read_bytes());selected=manifest.get(MANIFEST_KEY)
    if selected is None:return None
    need(os.environ.get('INTEGRATED_SANDBOX')=='1','arrival observation requires kernel isolation')
    host=os.environ.get('INTEGRATED_HOST_NET_NS');current=os.readlink('/proc/self/ns/net')
    need(host and host!=current,'arrival observation requires private network namespace')
    record_path=exact_ref(selected);need(record_path.stat().st_size<=32768,'bounded arrival record required')
    record=json.loads(record_path.read_bytes())
    need(type(record.get('schema')) is int and record['schema']==1 and record.get('enabled') is True
        and all(record.get(k) is False for k in ('entire_close_wall_upper_bound_claimed',
            'algorithm_or_clock_or_deadline_changed','production_files_modified','hardware_connected','motion_authorized')),
        'arrival record boolean/scope types differ')
    need(record==record_for_current_runtime(record['storage_binding'],original_source),
        'arrival record scope/source/deadline policy differs')
    canonical=manifest['canonical_source_sha256']
    for value in [selected,record['original_source']]+[dict(path=p,sha256=h) for p,h in record['source_files'].items()]:
        need(canonical.get(value['path'])==value['sha256'],'arrival record/source not bound by manifest')
        exact_ref(value)
    root=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']);destination=Path(output)
    need(root.is_absolute() and root.resolve(strict=True)==root and destination.is_absolute()
        and destination.resolve()==destination and root in destination.parents and destination.name==OUTPUT_NAME
        and not destination.exists(),'arrival output escapes its isolated owner or already exists')
    alias=json.loads((root/'storage_alias.json').read_bytes());binding=record['storage_binding'];s=root.stat()
    need(binding.get('backend')=='ssd' and binding.get('filesystem_type')=='ext4'
        and isinstance(binding.get('filesystem_uuid'),str) and binding['filesystem_uuid']
        and alias.get('host_path')==str(root) and alias.get('physical_storage_binding')==binding
        and alias.get('same_physical_output') is True and alias.get('copy_or_fallback') is False
        and alias.get('device')==s.st_dev and alias.get('inode')==s.st_ino,
        'arrival observer actual SSD alias/binding differs')
    return Selection(selected,destination)

class Selection:
    """Only diagnostic install can fail startup; later taps/close never escape."""
    def __init__(self,record,output):
        self.record=dict(record);self.output=Path(output);self.observer=None;self.errors=[]
        self.install_attempted=False;self.closed=False;self.summary=None
    def error(self,stage,exc):
        if len(self.errors)<32:
            try:message=str(exc)[:1000]
            except BaseException:message='exception string unavailable'
            self.errors.append(dict(stage=stage,type=type(exc).__name__,message=message))
    def install(self,module):
        need(not self.install_attempted,'arrival observer installation repeated')
        self.install_attempted=True
        try:
            runtime=importlib.import_module('.arrival_input_capture',__package__)
            self.observer=runtime.install(module,self.output,enabled=True)
            need(self.observer is not None,'selected arrival observer did not install')
        except BaseException as exc:
            self.error('install',exc);raise
    def observe_publication(self,topic,raw,description):
        if self.observer is None:return
        try:self.observer.observe_publication(topic,raw,description)
        except BaseException as exc:self.error('publication_tap',exc)
    def runtime_fields(self):
        return dict(arrival_input_capture=dict(record=self.record,output=str(self.output),
            installed=self.observer is not None,policy=POLICY,motion_authorized=False,
            algorithm_or_clock_or_deadline_changed=False))
    def close(self):
        if self.closed:return self.summary
        self.closed=True;result=None
        if self.observer is None:
            self.error('close',ValueError('selected observer was not installed'))
        else:
            try:
                result=self.observer.close()
                need(isinstance(result,dict),'arrival close summary must be a mapping')
                result=json.loads(json.dumps(result,allow_nan=False))
            except BaseException as exc:self.error('close',exc);result=None
        self.summary=dict(record=self.record,output=str(self.output),installed=self.observer is not None,
            complete=bool(isinstance(result,dict) and result.get('complete') is True and not self.errors),
            adapter_errors=list(self.errors),observer=result,motion_authorized=False,
            algorithm_failure_field_unchanged=True)
        return self.summary

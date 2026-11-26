"""DRAFT bounded offline NPZ recorder comparison. Default only describes.

Never a physics/task test. Must be staged and source-bound AFTER the live task.
Only /tmp carries benchmark writes; the isolated output gets one small summary.
"""
import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import random
import signal
import statistics
import sys
import tempfile
import time
import types
import zipfile

FRAMES = [449, 450, 451, 1500, 3189]
CAPS = dict(input_bytes=64*1024**2, decoded_bytes=128*1024**2,
            temporary_allocated_bytes=256*1024**2, wall_sec=60,
            single_append_sec=5, measured_trials=40, warmup_trials=10,
            negative_cases=16, total_append_calls=132)
CTX = dict(calls=0, root=None, start=None, deadline=None, maximum_allocated=0)


def need(value, reason):
    if not value:
        raise ValueError(reason)


def ref(path):
    path = Path(path)
    need(path.is_absolute() and path.resolve(strict=True) == path and path.is_file()
         and not path.is_symlink(), 'noncanonical input/source')
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def checked(value):
    need(ref(value['path']) == value, 'bound bytes changed: '+value['path'])
    return Path(value['path'])


def allocated():
    total = 0; seen = set()
    if CTX['root'] is not None:
        files = list(CTX['root'].rglob('*'))
        if len(files)>1000: raise RuntimeError('temporary file-count bound')
        for p in files:
            s = p.lstat(); key = (s.st_dev, s.st_ino)
            if key not in seen:
                total += s.st_blocks*512; seen.add(key)
    return total


def guard():
    if time.monotonic()>=CTX['deadline']: raise TimeoutError('total 60s compute bound')
    current = allocated(); CTX['maximum_allocated'] = max(CTX['maximum_allocated'], current)
    if current>CAPS['temporary_allocated_bytes']: raise RuntimeError('256MiB physical temporary bound')


def alarm(signum, frame):
    raise TimeoutError('append/total bounded wall timer')


def append(stream, value, frame, *, cycle=0, extra=None):
    guard(); CTX['calls'] += 1
    if CTX['calls']>CAPS['total_append_calls']: raise RuntimeError('append-call bound')
    signal.setitimer(signal.ITIMER_REAL, min(CAPS['single_append_sec'], CTX['deadline']-time.monotonic()))
    start = time.perf_counter_ns(); cpu = time.thread_time_ns()
    try:
        token = stream.append(value, simulation_time=value[1]['simulation_time_sec'],
                              cycle=cycle, frame_index=frame, **(extra or {}))
        timing = dict(wall_ns=time.perf_counter_ns()-start, thread_cpu_ns=time.thread_time_ns()-cpu)
    finally:
        signal.setitimer(signal.ITIMER_REAL, max(.000001, CTX['deadline']-time.monotonic()))
    if timing['wall_ns']>CAPS['single_append_sec']*1e9: raise TimeoutError('single append exceeded 5s')
    guard()
    return token, timing


def load_sources(sources, manifest):
    modules = []
    for branch in ('baseline', 'candidate'):
        package_name = '_bounded_npz_'+branch
        package = types.ModuleType(package_name); package.__path__ = []
        sys.modules[package_name] = package
        for name, key in [('evidence','evidence'),('unknown_packet','unknown_packet'),
                          ('sensor_stream',branch+'_stream')]:
            binding = sources[key]; path = checked(binding)
            need(manifest['canonical_source_sha256'].get(str(path)) == binding['sha256'],
                 'source is absent from manual canonical bindings')
            spec = importlib.util.spec_from_file_location(package_name+'.'+name, path)
            module = importlib.util.module_from_spec(spec)
            sys.modules[spec.name] = module; spec.loader.exec_module(module)
        modules.append(module)
    return modules


def same_arrays(left, right):
    import numpy as np
    return set(left) == set(right) and all(left[k].dtype == right[k].dtype
        and left[k].shape == right[k].shape
        and memoryview(np.ascontiguousarray(left[k])).cast('B')
        == memoryview(np.ascontiguousarray(right[k])).cast('B') for k in left)


def working_packet(meta, arrays):
    return arrays, {k:v for k,v in meta.items() if k != 'arrays_sha256'}


def decoded_header_bytes(path, bound, keys):
    """Bound decoded allocations BEFORE the unchanged original load_packet."""
    import numpy as np
    total = 0
    with zipfile.ZipFile(path) as archive:
        entries = archive.infolist()
        need(len(entries)==len(keys) and {x.filename for x in entries}=={k+'.npy' for k in keys}, 'NPZ header allowlist differs')
        for entry in entries:
            need(entry.file_size<=bound+65536, 'NPY entry exceeds frozen size bound')
            with archive.open(entry) as f:
                version=np.lib.format.read_magic(f)
                need(version in ((1,0),(2,0)), 'unsupported fixed NPY header version')
                read_header = np.lib.format.read_array_header_1_0 if version==(1,0) else np.lib.format.read_array_header_2_0
                shape, fortran, dtype = read_header(f)
                need(not dtype.hasobject and f.tell()<=65536, 'object/oversized NPY header')
                size=int(dtype.itemsize)
                for dimension in shape:
                    need(type(dimension) is int and dimension>=0, 'invalid NPY shape')
                    size*=dimension
                need(size<=bound and f.tell()+size==entry.file_size, 'declared NPY payload size differs')
                total+=size
    need(total<=bound,'decoded NPZ exceeds frozen bound')
    return total


def verify_packet(module, path, value):
    meta, arrays = module.load_packet(path)
    need({k:v for k,v in meta.items() if k != 'arrays_sha256'} == value[1]
         and same_arrays(arrays, value[0]), 'output sensor bytes/metadata changed')
    return meta['arrays_sha256']


def inode(path):
    s = path.stat(); return s.st_dev, s.st_ino


def trial(branch, item, directory, modules):
    module = modules[branch == 'B']; frame = item['frame']
    directory.mkdir(); public = module.SensorStream(directory/'public', item['run_id'])
    derived = module.SensorStream(directory/'derived', item['run_id']); token = None
    try:
        token, pub = append(public, item['public'], frame,
            extra={'seal':True} if branch == 'B' else None)
        _, der = append(derived, item['derived'], frame,
            extra={'reuse_from':token} if branch == 'B' else None)
        source = public.directory/('frame_%06d'%frame)/'sensor.npz'
        target = derived.directory/('frame_%06d'%frame)/'sensor.npz'
        reused = inode(source) == inode(target)
        expected = branch == 'B' and same_arrays(item['public'][0], item['derived'][0])
        need(reused == expected, 'actual inode reuse decision differs')
        pub_sha = verify_packet(module, source.parent, item['public'])
        der_sha = verify_packet(module, target.parent, item['derived'])
        return dict(branch=branch, frame=frame, public=pub, derived=der,
            net_wall_ns=pub['wall_ns']+der['wall_ns'],
            net_thread_cpu_ns=pub['thread_cpu_ns']+der['thread_cpu_ns'], reused=reused,
            public_npz_sha256=pub_sha, derived_npz_sha256=der_sha)
    finally:
        # Release the one-frame opt-in seal outside the measured intervals.
        # This mutates only this temporary recorder, never a live recorder.
        if branch == 'B': public._last_seal = None
        token = None


def negative(name, item, directory, module):
    import numpy as np
    directory.mkdir(); frame = item['frame']; pub = module.SensorStream(directory/'public',item['run_id'])
    der = module.SensorStream(directory/'derived',item['run_id']); token, _ = append(pub,item['public'],frame,extra={'seal':True})
    value = ({k:v.copy() for k,v in item['public'][0].items()}, dict(item['public'][1]))
    source = pub.directory/('frame_%06d'%frame)/'sensor.npz'; cycle = 0
    must_reject = name in ('run','cycle','joint_shape','old_seal','source_bytes','source_symlink')
    old_link = module.os.link
    try:
        if name in ('sequence','stamp_ns'): value[1][name] += 1
        elif name == 'frame': frame += 1
        elif name == 'run': value[1]['run_id'] += '-wrong'
        elif name == 'cycle': cycle = 1
        elif name in ('color_bit','depth_bit','tool_bit'):
            key = dict(color_bit='color_bgr',depth_bit='depth_raw',tool_bit='T_tool_camera_link')[name]
            value[0][key].view(np.uint8).reshape(-1)[24 if name == 'tool_bit' else 0] ^= 1
        elif name == 'joint_dtype': value[0]['joint_positions'] = value[0]['joint_positions'].astype(np.float32)
        elif name == 'joint_shape': value[0]['joint_positions'] = value[0]['joint_positions'].reshape(2,3)
        elif name == 'base_signed_zero':
            # Flip a zero element's sign, preserving the exact transform value.
            t = value[0]['T_base_camera_link']; indexes = np.argwhere(t == 0.)
            need(len(indexes)>0, 'signed-zero negative needs a source zero')
            i,j = indexes[0]; t[i,j] = -0. if not np.signbit(t[i,j]) else 0.
        elif name == 'old_seal':
            meta = dict(value[1]); meta['simulation_time_sec'] += .002
            meta['stamp_ns'] += 2_000_000; meta['sequence'] += 1
            append(pub,(value[0],meta),frame+1,extra={'seal':True})
        elif name == 'source_bytes': source.write_bytes(b'constructed source mutation')
        elif name == 'source_symlink':
            backup=directory/'backup.npz'; backup.write_bytes(source.read_bytes()); source.unlink(); source.symlink_to(backup)
        elif name == 'exdev':
            import errno
            def denied(*args, **kwargs): raise OSError(errno.EXDEV,'constructed EXDEV')
            module.os.link = denied
        else: raise ValueError('unknown fixed negative')
        rejected = None
        try: append(der,value,frame,cycle=cycle,extra={'reuse_from':token})
        except (ValueError, FileExistsError) as exc: rejected = str(exc)
        need(bool(rejected) == must_reject, 'negative rejection differs: '+name)
        if rejected:
            need(not (der.directory/'frames.jsonl').exists(), 'rejected input committed an index')
        else:
            target = der.directory/('frame_%06d'%frame)/'sensor.npz'
            need(inode(source) != inode(target), 'negative reused an archive: '+name)
            verify_packet(module,target.parent,value)
        return dict(name=name,passed=True,refused_reuse=True,packet_rejected=must_reject,reason=rejected)
    finally:
        module.os.link = old_link; pub._last_seal = None; token = None


def execute(criteria_path, criteria_sha):
    need(os.environ.get('INTEGRATED_SANDBOX') == '1', 'isolated launch required')
    need(all(os.environ.get(k)=='1' for k in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS')),
         'one-thread isolated numerical environment required')
    need(ref(criteria_path)['sha256'] == criteria_sha, 'criteria identity changed')
    cfg = json.loads(Path(criteria_path).read_bytes())
    need(cfg['schema']==1 and cfg['kind']=='bounded_same_frame_npz_component_ab'
         and cfg['caps']==CAPS and cfg['automatic_retry'] is False, 'frozen finite plan differs')
    need(len(cfg['cpus'])==1 and cfg['cpus']==sorted(os.sched_getaffinity(0)), 'one fixed source-bound CPU required')
    checked(cfg['plan']); manifest = json.loads(checked(cfg['source_manifest']).read_bytes())
    need(manifest['canonical_source_sha256'].get(str(Path(__file__).resolve())) == ref(Path(__file__).resolve())['sha256'],
         'runner absent from manual source binding')
    old_manifest=json.loads(checked(cfg['original_source_manifest']).read_bytes())
    input_manifest=json.loads(checked(cfg['input_run_source_manifest']).read_bytes())
    for key in ('baseline_stream','evidence','unknown_packet'):
        binding=cfg['sources'][key]
        need(all(x['canonical_source_sha256'].get(binding['path'])==binding['sha256']
             for x in (old_manifest,input_manifest)), 'baseline/dependency differs between1231/1263')
    modules = load_sources(cfg['sources'],manifest)
    need([x['frame_index'] for x in cfg['inputs']]==FRAMES, 'five fixed frame inputs required')
    source_refs = [cfg['fault_configuration'],cfg['fault_events'],cfg['sealed_worker']]
    for item in cfg['inputs']: source_refs += [item[s][k] for s in ('public','derived') for k in ('metadata','archive')]
    paths = {v['path']:v for v in source_refs}
    total_input = sum(Path(p).stat().st_size for p in paths)
    need(total_input<=CAPS['input_bytes'], '64MiB input cap')
    decoded_bounds = [x[s]['decoded_nbytes_bound'] for x in cfg['inputs'] for s in ('public','derived')]
    need(all(type(x) is int and x>0 for x in decoded_bounds)
         and sum(decoded_bounds)+6*max(decoded_bounds)<=CAPS['decoded_bytes'],
         'fixed decoded-input bounds plus six-frame transient reserve exceed 128MiB')
    for value in paths.values(): checked(value)
    header_sizes=[decoded_header_bytes(Path(x[s]['archive']['path']),x[s]['decoded_nbytes_bound'],
        modules[0].load_packet.__globals__['ARRAY_KEYS']) for x in cfg['inputs'] for s in ('public','derived')]
    need(sum(header_sizes)+6*max(header_sizes)<=CAPS['decoded_bytes'], 'actual NPY header allocation bound exceeds128MiB')
    worker = json.loads(Path(cfg['sealed_worker']['path']).read_bytes())
    need(worker['finalization_complete'] is True and worker['finalization_exit_code']==0
         and worker['run_id']==cfg['run_id'], 'input run is not sealed')
    events = [json.loads(x) for x in Path(cfg['fault_events']['path']).read_text().splitlines()]
    receipts = {x['frame_index']:x for x in events if x['frame_index'] in FRAMES}
    need(set(receipts)==set(FRAMES), 'fixed source fault receipts missing')
    items=[]; decoded=0; maximum=0
    for frozen in cfg['inputs']:
        item=dict(frame=frozen['frame_index'],run_id=cfg['run_id'])
        for side in ('public','derived'):
            meta_path=Path(frozen[side]['metadata']['path']); array_path=Path(frozen[side]['archive']['path'])
            need(meta_path.name=='sensor.json' and array_path==meta_path.with_name('sensor.npz'), 'source packet path differs')
            meta, arrays=modules[0].load_packet(meta_path.parent)
            need(meta['run_id']==cfg['run_id'] and meta['arrays_sha256']==frozen[side]['archive']['sha256'], 'source packet identity differs')
            size=sum(a.nbytes for a in arrays.values()); decoded+=size; maximum=max(maximum,size)
            need(size<=frozen[side]['decoded_nbytes_bound'], 'decoded source differs from frozen size bound')
            need(decoded+6*maximum<=CAPS['decoded_bytes'], '128MiB decoded and temporary-array reserve')
            for a in arrays.values(): a.setflags(write=False)
            item[side]=working_packet(meta,arrays)
        need(item['public'][1]==item['derived'][1], 'same-frame metadata not equal')
        receipt=receipts[item['frame']]
        need(receipt['run_id']==cfg['run_id'] and receipt['source_stamp_ns']==item['public'][1]['stamp_ns']
             and receipt['sequence']==item['public'][1]['sequence']
             and receipt['simulation_time_sec']==item['public'][1]['simulation_time_sec']
             and receipt['object_truth_used'] is False,
             'fault receipt source identity differs')
        items.append(item)
    need(not same_arrays(items[0]['public'][0],items[0]['derived'][0])
         and all(same_arrays(x['public'][0],x['derived'][0]) for x in items[1:]), 'fixed positive/negative byte evidence differs')
    v=os.statvfs('/tmp'); need(v.f_bavail*v.f_frsize>=1024**3,'at least 1GiB free /tmp required')
    CTX['root']=Path(tempfile.mkdtemp(prefix='npz_ab_',dir='/tmp')); guard()
    resources_before=dict(affinity=sorted(os.sched_getaffinity(0)),loadavg=list(os.getloadavg()),
        tmp_device=CTX['root'].stat().st_dev,tmp_free_bytes=v.f_bavail*v.f_frsize,
        python=sys.version,numpy=sys.modules['numpy'].__version__)
    samples=[]; warm=[]; negatives=[]
    for item in items:
        for arm in ('A','B'): warm.append(trial(arm,item,CTX['root']/('warm_%d_%s'%(item['frame'],arm)),modules))
    need(len(warm)==10,'ten warmup trials required')
    negatives.append(dict(name='actual449_active_fault',passed=not warm[1]['reused'],refused_reuse=True,packet_rejected=False))
    names=['sequence','stamp_ns','frame','run','cycle','color_bit','depth_bit','tool_bit',
           'joint_dtype','joint_shape','base_signed_zero','old_seal','source_bytes','source_symlink','exdev']
    for name in names:
        negatives.append(negative(name,items[1],CTX['root']/('negative_'+name),modules[1])); guard()
    need(len(negatives)==16 and all(x['passed'] for x in negatives),'sixteen bounded functional negatives required')
    order=list(items); random.Random(20261112).shuffle(order)
    for block, sequence, current in [(0,'ABBA',order),(1,'BAAB',list(reversed(order)))]:
        for item in current:
            for arm in sequence:
                row=trial(arm,item,CTX['root']/('trial_%02d'%len(samples)),modules)
                row.update(block=block,order_index=len(samples)); samples.append(row); guard()
    need(len(samples)==40,'forty measured trials required')
    need(CTX['calls']==131,'exact fixed131 append coverage required')
    comparisons=[]
    for item in items:
        frame=item['frame']; rows={a:[s for s in samples if s['frame']==frame and s['branch']==a] for a in ('A','B')}
        need(all(len(x)==4 for x in rows.values()),'balanced four-per-arm frame coverage required')
        med={a:{k:statistics.median(x[k] for x in rows[a]) for k in ('net_wall_ns','net_thread_cpu_ns')} for a in rows}
        gain={k:1.-med['B'][k]/med['A'][k] for k in ('net_wall_ns','net_thread_cpu_ns')}
        for arm in med:
            for stage in ('public','derived'):
                for metric in ('wall_ns','thread_cpu_ns'):
                    med[arm][stage+'_'+metric]=statistics.median(x[stage][metric] for x in rows[arm])
        public_extra={k:med['B']['public_'+k]-med['A']['public_'+k] for k in ('wall_ns','thread_cpu_ns')}
        comparisons.append(dict(frame=frame,median=med,net_reduction_fraction=gain,
            public_append_extra_cost_ns=public_extra,
            screening_passed=all(g>=(-.10 if frame==449 else .10) for g in gain.values())))
    guard()
    return dict(status='completed',functional_passed=True,performance_screening_passed=all(x['screening_passed'] for x in comparisons),
        criteria=ref(criteria_path),source_manifest=cfg['source_manifest'],sources=cfg['sources'],
        frozen_inputs=cfg['inputs'],fault_configuration=cfg['fault_configuration'],fault_events=cfg['fault_events'],
        input_bytes=total_input,decoded_input_bytes=decoded,decoded_reserve_bytes=decoded+6*maximum,
        header_declared_decoded_input_bytes=sum(header_sizes),resources_before=resources_before,
        resources_after=dict(affinity=sorted(os.sched_getaffinity(0)),loadavg=list(os.getloadavg())),
        maximum_temporary_allocated_bytes=CTX['maximum_allocated'],temporary_files_ephemeral=True,
        warmup=warm,negative_cases=negatives,samples=samples,comparisons=comparisons,
        cache_scope='warm input arrays; fresh per-trial public append/readback; no cache flush',
        fault_transform_timing='excluded common frozen transform; original receipts preserved',
        public_seal_cost_included=True,public_and_derived_costs_separately_recorded=True,
        qualification_passed=None,simulation_phase_success=None,full_task_success=None,
        physical_steps=0,hardware_connected=False,lift_tested=False)


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('operation',choices=('describe','run'),nargs='?',default='describe')
    p.add_argument('--criteria',type=Path); p.add_argument('--criteria-sha256'); args=p.parse_args()
    if args.operation=='describe':
        print(json.dumps(dict(frames=FRAMES,caps=CAPS,physical_steps=0,executed=False,
            source_staging='manual canonical bindings; never overwrite live worktree sources'))); return
    need(args.criteria and args.criteria_sha256,'explicit immutable criteria required')
    CTX['start']=time.monotonic(); CTX['deadline']=CTX['start']+CAPS['wall_sec']
    old=signal.signal(signal.SIGALRM,alarm); signal.setitimer(signal.ITIMER_REAL,CAPS['wall_sec'])
    result=dict(status='incomplete',criteria_path=str(args.criteria),functional_passed=False,performance_screening_passed=None,
        physical_steps=0,qualification_passed=None,simulation_phase_success=None,full_task_success=None)
    try: result=execute(args.criteria,args.criteria_sha256)
    except Exception as exc: result['failure']=dict(type=type(exc).__name__,reason=str(exc))
    finally:
        signal.setitimer(signal.ITIMER_REAL,0); signal.signal(signal.SIGALRM,old)
        result.update(wall_sec=time.monotonic()-CTX['start'],actual_append_calls=CTX['calls'],
            no_physics_modules_imported=not any(n.startswith('mujoco') for n in sys.modules))
        if result['wall_sec']>=CAPS['wall_sec']: result.update(status='incomplete',functional_passed=False,performance_screening_passed=None)
        out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'npz_ab_results.json'
        with out.open('x') as f: json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(dict(status=result['status'],functional_passed=result['functional_passed'],
        performance_screening_passed=result['performance_screening_passed'],physical_steps=0)))
    if result['status']!='completed': raise SystemExit(1)


if __name__=='__main__': main()

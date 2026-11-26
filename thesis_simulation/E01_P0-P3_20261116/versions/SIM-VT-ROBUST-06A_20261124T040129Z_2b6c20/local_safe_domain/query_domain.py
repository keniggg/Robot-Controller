"""Deterministic all-pair FCL batch with a fixed native checker and only static FK."""
from common import *
import concurrent.futures, subprocess, tempfile, time
start=time.monotonic()
poses=[]
def add(group,tag,q,inside=True):
    if inside:assert np.all(q>=lo) and np.all(q<=hi)
    poses.append(dict(pose='s'+str(len(poses)),group=group,tag=tag,inside=inside,q8=q.tolist()))
add('center','reference',center)
def perturb(indices,signs):
    q=center.copy()
    for i,s in zip(indices,signs):q[i]=hi[i] if s==1 else lo[i]
    return q
for i in range(8):
    for s in [-1,1]:add('single',f'{i}:{s}',perturb([i],[s]))
for ij in itertools.combinations(range(8),2):
    for signs in itertools.product((-1,1),repeat=2):
        add('paired','_'.join(map(str,ij+signs)),perturb(ij,signs))
for signs in itertools.product((-1,1),repeat=6):
    add('six_joint',''.join('+' if u==1 else '-' for u in signs),perturb(range(6),signs))
for signs in itertools.product((-1,1),repeat=2):
    add('slider_common' if signs[0]==signs[1] else 'slider_differential',str(signs),perturb((6,7),signs))
for signs in itertools.product((-1,1),repeat=8):
    add('eight_joint_corner',''.join('+' if u==1 else '-' for u in signs),perturb(range(8),signs))
rng=np.random.default_rng(config['seed'])
for i in range(config['interior_count']):add('interior',str(i),rng.uniform(lo,hi))
c=json.loads(bound('geometry/range_receipt.json').read_text())['states']['counterexample']
add('external_full_travel_counterexample','known forbidden pose outside local domain',np.array(c['q8']),False)
# Tags overlap for explicit slider modes. Only query the physical state once.
unique={};aliases={}
for a in poses:
    key=tuple(a['q8'])
    a['native_query_id']=unique.setdefault(key,a['pose'])
    aliases.setdefault(a['native_query_id'],[]).append(a['pose'])
csvwrite(HERE/'local_static_states.csv',[dict(**{k:v for k,v in p.items() if k!='q8'},**dict(zip(axes,p['q8']))) for p in poses])
transforms={}
for q,key in unique.items():
    rot,pos=fk(np.asarray(q));transforms[key]=np.column_stack((rot.reshape(-1,9),pos))
binary=bound('geometry/fcl_bench_static')
env=dict(os.environ,LD_LIBRARY_PATH='/opt/ros/noetic/lib/x86_64-linux-gnu:/opt/ros/noetic/lib',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
with tempfile.TemporaryDirectory(prefix='native_batch_',dir=HERE) as tmp:
    tmp=Path(tmp);shapes=tmp/'compiled_shapes.bin';native_input(shapes)
    def query(chunk):
        query_path=tmp/('posed_'+chunk[0])
        with query_path.open('w') as f:
            for s in chunk:
                f.write(s+'\n');np.savetxt(f,transforms[s],fmt='%.17g')
                f.write(str(len(pairs))+'\n');np.savetxt(f,pairs,fmt='%d')
        result=subprocess.run([str(binary),str(shapes),str(query_path)],env=env,timeout=900,capture_output=True,check=True,text=True)
        fields=list(csv.DictReader(io.StringIO(result.stdout)))
        assert len(fields)==len(chunk)*85
        return fields
    # Bound queue imbalance by round-robin rather than spawning a native process per state.
    keys=list(transforms);workers=config['fcl_workers']
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as ex:
        rows=sum(ex.map(query,[keys[k::workers] for k in range(workers)]),[])
rows.sort(key=lambda x:(int(x['pose'][1:]),int(x['i']),int(x['j'])))
for r in rows:r.update(geom_i=names[int(r['i'])],geom_j=names[int(r['j'])])
csvwrite(HERE/'all_native_pairs.csv',rows)
hits=[]; summaries=[]
for p in poses:
    rs=[r for r in rows if r['pose']==p['native_query_id']]
    assert {(int(r['i']),int(r['j'])) for r in rs}==set(pairs)
    minimum=min(rs,key=lambda r:float(r['distance_m']))
    bad=[r for r in rs if r['collision']=='1']
    summaries.append(dict(pose=p['pose'],native_query_id=p['native_query_id'],group=p['group'],is_local=p['inside'],hits=len(bad),min_distance_m=minimum['distance_m'],limiting_pair=minimum['geom_i']+'|'+minimum['geom_j']))
    for r in bad:hits.append(dict(pose=p['pose'],is_in_local_domain=p['inside'],geom_i=r['geom_i'],geom_j=r['geom_j'],q8=p['q8'],distance_semantics='native FCL intersection; unsigned separation zero'))
assert len(hits)>=6
csvwrite(HERE/'local_collision_counterexamples.csv',hits);csvwrite(HERE/'local_static_summary.csv',summaries)
dump(HERE/'fcl_readback.json',dict(native_query_count=len(unique),labelled_configurations=len(poses),all_pair_rows=len(rows),pairs=85,local_hit_count=sum(s['hits'] for s in summaries if s['is_local']),external_positive_control_hits=sum(s['hits'] for s in summaries if not s['is_local']),checker_sha256=sha(binary),min_local_sampled_clearance_m=min(float(s['min_distance_m']) for s in summaries if s['is_local']),runtime_s=time.monotonic()-start,workers=workers,integrations=0,controls_written=0,rendering=0))

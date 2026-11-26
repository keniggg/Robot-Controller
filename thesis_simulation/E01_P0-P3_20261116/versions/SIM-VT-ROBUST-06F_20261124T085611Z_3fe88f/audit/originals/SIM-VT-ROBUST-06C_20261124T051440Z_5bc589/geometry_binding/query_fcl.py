"""Static all-pair FCL readback on A, B, C and the extrema of frozen J1."""
import io, subprocess, tempfile
from common import *
b=json.loads((ROOT/'equilibrium/bound_candidate.json').read_bytes())
old=json.loads((ROOT/'equilibrium/three_equilibria.json').read_bytes())
path=np.load(ROOT/'equilibrium_search/bench_path.npz')['ref']
qs={'A_original_static':old['A_original_reference']['q8'],'B_compensated_static':b['q8'],'C_bound_old_start':old['C_old_108_restored_reference']['q8']}
for index in [np.argmax(path[:,0]),np.argmin(path[:,0])]:
    q=np.array(b['q8']);q[0]=path[index,0];qs[f'B_J1_row_{index}']=q.tolist()
binary=bound('geometry/fcl_bench_static')
with tempfile.TemporaryDirectory(dir=HERE) as directory:
    temp=Path(directory);shapes=temp/'shapes';native_input(shapes)
    with (temp/'query').open('w') as f:
        for name,q in qs.items():
            assert np.all(lo<=q) and np.all(q<=hi)
            rot,xyz=fk(np.array(q))
            f.write(name+'\n');np.savetxt(f,np.column_stack((rot.reshape(-1,9),xyz)),fmt='%.17g')
            f.write(str(len(pairs))+'\n');np.savetxt(f,pairs,fmt='%d')
    env=dict(os.environ,LD_LIBRARY_PATH='/opt/ros/noetic/lib/x86_64-linux-gnu:/opt/ros/noetic/lib',OMP_NUM_THREADS='1')
    result=subprocess.run([str(binary),str(shapes),str(temp/'query')],check=True,env=env,timeout=60,capture_output=True,text=True)
    rows=list(csv.DictReader(io.StringIO(result.stdout)))
assert len(rows)==len(qs)*85
for row in rows:row.update(geometry_1=names[int(row['i'])],geometry_2=names[int(row['j'])])
csvwrite(HERE/'native_pairs.csv',rows)
summary={}
for name,q in qs.items():
    subset=[r for r in rows if r['pose']==name]
    assert {(int(r['i']),int(r['j'])) for r in subset}==set(pairs) and all(r['collision']=='0' for r in subset)
    worst=min(subset,key=lambda r:float(r['distance_m']))
    summary[name]=dict(q8=q,minimum_m=float(worst['distance_m']),pair=[worst['geometry_1'],worst['geometry_2']],checked=len(subset),collisions=0)
dump(HERE/'fcl_readback.json',dict(executable_sha256=sha(binary),bindings_sha256=b['model_sha256'],scene_sha256=b['scene_sha256'],
     roster_sha256=sha(bound('geometry/pair_roster.csv')),native_call='FCL BVH triangle distance and collision static query; compiled MuJoCo meshes, attached boxes and unchanged pair roster',poses=summary,
     physical_steps=0,movements=0))
print(len(rows),'pairs, all clear',summary['B_compensated_static'])

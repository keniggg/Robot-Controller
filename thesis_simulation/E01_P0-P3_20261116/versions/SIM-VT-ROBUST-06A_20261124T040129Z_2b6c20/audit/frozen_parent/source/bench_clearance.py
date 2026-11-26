"""Read geometry at the same native sample. The worker must serialize this call with its own step.
Static triangle-FCL helper and exporter for the registered bench. No process controls the robot.
"""
import csv, hashlib, io, json, os, struct, subprocess, tempfile
from pathlib import Path
import numpy as np
from measurement_clearance import PairRoster
from measurement_geometry import state_digest
ROOT=Path(__file__).resolve().parents[1]
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
class BenchClearance:
    def __init__(self,mj,model,private_directory):
        self.model=model
        self.tmp=tempfile.TemporaryDirectory(prefix='geom_',dir=private_directory)
        self.directory=Path(self.tmp.name)
        self.native=ROOT/'geometry/fcl_bench_static'
        self.roster=PairRoster(ROOT/'geometry/pair_roster.csv')
        self.geometry=ROOT/'geometry/range_receipt.json'
        receipt=json.loads(self.geometry.read_bytes())
        self.model_hash=receipt['model_sha256']
        self.scene_hash=receipt['scene_contract_sha256']
        assert sha(ROOT/'models/stop_bench/model.xml')==self.model_hash and sha(ROOT/'models/stop_bench/scene_contract.json')==self.scene_hash
        self.ids=[i for i in range(model.ngeom) if model.geom_contype[i] or model.geom_conaffinity[i]]
        self.labels=[]
        self.qadr=[int(model.jnt_qposadr[mj.mj_name2id(model,mj.mjtObj.mjOBJ_JOINT,n)]) for n in ['Joint'+str(i) for i in range(1,7)]+['left_finger','right_finger']]
        self.shapes=self.directory/'shapes'
        with self.shapes.open('xb') as f:
            f.write(struct.pack('<i',len(self.ids)))
            for g in self.ids:
                if model.geom_type[g]==mj.mjtGeom.mjGEOM_MESH:
                    i=int(model.geom_dataid[g])
                    self.labels.append(model.mesh(i).name)
                    a,n=int(model.mesh_vertadr[i]),int(model.mesh_vertnum[i])
                    b,m=int(model.mesh_faceadr[i]),int(model.mesh_facenum[i])
                    f.write(struct.pack('<ii',n,m))
                    model.mesh_vert[a:a+n].astype('<f8').tofile(f)
                    model.mesh_face[b:b+m].astype('<i4').tofile(f)
                else:
                    assert model.geom_type[g]==mj.mjtGeom.mjGEOM_BOX
                    self.labels.append(model.geom(g).name)
                    f.write(struct.pack('<i3d',0,*(2*model.geom_size[g])))
        assert sha(self.shapes)==receipt['compiled_geometry_stream_sha256'] and len(self.labels)==len(set(self.labels))
    def read(self,data,source_step):
        qhash=state_digest(data.qpos[self.qadr])
        sim_time=float(data.time)
        identity=dict(model_hash=self.model_hash,scene_hash=self.scene_hash,source_step=source_step,q8_sha256=qhash)
        tf=np.column_stack((data.geom_xmat[self.ids],data.geom_xpos[self.ids])).copy()
        query=self.directory/'pose.txt'
        with query.open('w') as f:
            f.write('s'+str(source_step)+'\n')
            np.savetxt(f,tf,fmt='%.17g')
            pairs=sorted((self.labels.index(a),self.labels.index(b)) for a,b in self.roster.pairs)
            f.write(str(len(pairs))+'\n')
            np.savetxt(f,pairs,fmt='%d')
        libenv=dict(os.environ,LD_LIBRARY_PATH='/opt/ros/noetic/lib/x86_64-linux-gnu:/opt/ros/noetic/lib')
        run=subprocess.run([str(self.native),str(self.shapes),str(query)],timeout=30,check=False,capture_output=True,text=True,env=libenv)
        if run.returncode: raise RuntimeError((run.returncode,run.stderr[:2048]))
        rows=list(csv.DictReader(io.StringIO(run.stdout)))
        for r in rows:
            assert r['pose']=='s'+str(source_step)
            r.update(geom_i=self.labels[int(r['i'])],geom_j=self.labels[int(r['j'])])
        assert qhash==state_digest(data.qpos[self.qadr]) and sim_time==data.time
        raw=dict(**identity,required_set_sha256=self.roster.sha256,rows=rows,sim_time_s=sim_time,
                 collision_semantics='unsigned separation; 0 on intersection, explicit collision flag', fcl_binary_sha256=sha(self.native))
        summary=self.roster.summarize(raw,identity)
        summary['overlapping_pairs']=[[r['geom_i'],r['geom_j']] for r in rows if r['collision']=='1']
        return summary,raw
    def close(self):
        self.tmp.cleanup()

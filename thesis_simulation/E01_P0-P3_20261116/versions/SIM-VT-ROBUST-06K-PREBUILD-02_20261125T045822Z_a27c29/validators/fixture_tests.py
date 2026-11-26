"""Create software-only materials and exercise the eight CLI entry points in a fresh directory."""
import argparse,csv,io,json,struct,subprocess,sys
from pathlib import Path
import numpy as np
from evidence import ROOT,XML,RECIPE,STAGES,sha,basis,object_bytes,strict_json,table
from evaluate import checked_pairs,refs,nums
def run(out):
    out=out.resolve();out.mkdir(exist_ok=False)
    files={}; blobs=out/'inputs';blobs.mkdir()
    def add(key,buf,suffix='.json'):
        p=blobs/(key+suffix);p.write_bytes(buf);files[key]=dict(path='inputs/'+p.name,sha256=sha(buf))
    marker=b'SYNTHETIC SOFTWARE-TEST MARKER: contains no model bytes.\n'
    add('model_blob',marker,'.txt')
    ident=dict(build_id='synthetic-postbuild-interface',model_sha256=sha(marker))
    def doc(key,**values):add(key,object_bytes(dict(**ident,**values)))
    doc('origin',scope='synthetic',source_recipe_sha256=RECIPE,xml_sha256=XML)
    for stage in STAGES:doc('raw_'+stage,stage=stage,mode='synthetic',producer_instance='software-fixture',postbuild_step_calls=0)
    # Generated synthetic readbacks follow the independently pinned XML-derived schema.
    f=strict_json(basis('structure.json'));bodies=['world']+['Link%d'%i for i in range(1,9)]+['fixed_base_mount','bench_fixed_boundary']
    joints=[];servos=[]
    for i,row in enumerate(f['fields']):
        j,a=row['joint'],row['actuator'];kp,kv=float(a['kp']),float(a['kv'])
        joints.append(dict(name=j['joint'],qpos_address=i,velocity_address=i,type=3 if j['type']=='hinge' else 2,limited=1,
            joint_actuator_force_limited=1,body_id=bodies.index(j['parent_body']),range=nums(j['model_range']),
            axis=nums(j['axis']),joint_actuator_force_range=nums(j['joint_axis_force_range'])))
        servos.append(dict(name=a['name'],joint_id=i,transmission=0,dynamic_type=0,gain_type=0,bias_type=1,control_limited=1,
            force_limited=1,control_range=nums(a['ctrlrange']),force_range=nums(a['forcerange']),
            gain_parameters=[kp]+[0.]*9,bias_parameters=[0.,-kp,-kv]+[0.]*7))
    meshes=[dict(name=r['mesh'],faces=int(r['triangles']),vertices=3) for r in table(basis('meshes.csv'))]
    names=[m['name'] for m in meshes];geom=[]
    for r in f['geom_records']:
        a=r['at'];mesh='mesh' in a
        body=next((n for k,n in reversed(r['parents']) if k=='body'),'world')
        geom.append(dict(contype=int(a.get('contype',1)),conaffinity=int(a.get('conaffinity',1)),type=7 if mesh else 6,
              name=a.get('name'),resource=names.index(a['mesh']) if mesh else -1,body=bodies.index(body),
              size_m=nums(a.get('size','0 0 0')),pos_m=nums(a.get('pos','0 0 0'))))
    camera=f['camera']['mjcf_record']
    doc('structure',fields=dict(nq=8,nv=8,nu=8,nbody=11,njnt=8,nplugin=0,neq=1,nmesh=10,dt_s=.002,
            gravity_m_s2=[0,0,-9.81],iterations=100,solver=2,integrator=3,joints=joints,servos=servos,
            equalities=[dict(name=f['equality']['name'],type=2,obj1=6,obj2=7,active_at_reset=1,data=[0.,-1,0,0,0],solref=[.004,1.])],
            meshes=meshes,geometries=geom,ngeom_render_and_collision=len(geom)),body_names=bodies,excluded_bodies=[['world','Link1']],
            fixed_camera=dict(name=camera['name'],body='Link6',mode=0,resolution=[653,489],pos=nums(camera['pos']),quat=nums(camera['quat'])))
    rr=refs();q=rr[0];z=[0.]*8
    doc('equilibrium',q8=q,dq8=z,qacc_warmstart=z,qacc_residual=z)
    st=struct.pack('<108d',0.,*q,*z,*z,*q,*([0.]*74),1.)
    add('state_before',st,'.bin');add('state_after',st,'.bin')
    nd=dict(model_object='fixture-m',data_object='fixture-d',process_instance='fixture-p',
            state_before_sha256=sha(st),state_after_sha256=sha(st))
    doc('state_native',**nd,state_spec=8191,state_size=108,time_before=0,time_after=0)
    pairs=[dict(i=i,j=j,collision=False,clearance_m=.1) for i,j in checked_pairs()]
    doc('fcl',**nd,pairs=pairs,core_sha256=sha(basis('same_state.cpp')))
    doc('terminal_shape',coordinates=24,radius_den=32)
    doc('terminal_kernel',scope='strip5_native_full_warmstart',radius_den=32,rho_schur='.9',direct_gain='.9',roundoff_W='0',roundoff_P='0')
    nodes=[]
    def node(parent,region,depth):
        cid=str(len(nodes));c=dict(id=cid,parent=parent,region=region,cost_W_upper='0.0',residual_P_upper='0.0',children=[]);nodes.append(c)
        if depth<5:
            ax=depth%2;l,h=region[ax];cut=(l+h)/2;c.update(axis=ax,cut=cut)
            for k in (0,1):
                r=[a.copy() for a in region];r[ax][1-k]=cut
                c['children'].append(node(cid,r,depth+1))
        return cid
    root=node(None,[[-1.,1.],[-1.,1.]],0)
    doc('terminal',kernel_sha256=files['terminal_kernel']['sha256'],shape_sha256=files['terminal_shape']['sha256'],root=root,nodes=nodes)
    doc('local_geometry',lower=[-4.]*8,upper=[4.]*8,unresolved=0,pair_lower_m=[dict(i=i,j=j,lower_m=.1) for i,j in checked_pairs()])
    x=np.zeros((247,204,24));x[:,:,:8]=q
    box=np.zeros((247,203,8,4));box[:,:,:,0]=q;box[:,:,:,1]=q
    stream=io.BytesIO()
    np.savez_compressed(stream,x=x,box=box,membership_squared_lo=np.zeros(x.shape[:2]),membership_squared_hi=np.zeros(x.shape[:2]),references=np.array(rr))
    add('graph',stream.getvalue(),'.npz')
    doc('graph_meta',terminal_sha256=files['terminal']['sha256'],terminal_shape_sha256=files['terminal_shape']['sha256'],source_state_sha256=sha(st),reference_csv_sha256=sha(basis('reference.csv')))
    def manifest(label, entries):
        p=out/(label+'.json');p.write_bytes(object_bytes(dict(**ident,schema='06K-PREBUILD/post-build/v1',mode='synthetic',mujoco_version='3.2.3',xml_sha256=XML,source_recipe_sha256=RECIPE,files=entries)));return p
    base=manifest('fixture_manifest',files)
    cases=[]
    def check(id,stage,m,expected,fixture=True):
        pin=sha(m.read_bytes());argv=[sys.executable,'-B',str(ROOT/(stage+'_check.py')),'--manifest',str(m),'--manifest-sha256',pin,'--ledger',str(out/'ledger')]
        if fixture:argv.append('--fixture')
        proc=subprocess.run(argv,capture_output=True,text=True)
        try: msg=json.loads(proc.stdout);obs=msg.get('reason',msg['status']).replace('ValueError: ','')
        except ValueError:obs=proc.stderr.strip()
        rc=0 if expected=='FIXTURE_CONSISTENT' else 3 if expected=='ATTEMPT_ALREADY_RESERVED_NO_RETRY' else 1
        cases.append(dict(id=id,stage=stage,expected=expected,observed=obs,**{'pass':obs==expected and rc==proc.returncode},
                     exit_code=proc.returncode,raw_result=str(Path('ledger')/stage/pin/'result.json')))
    for stage in STAGES:check('POS_'+stage,stage,base,'FIXTURE_CONSISTENT')
    def altered(id,stage,key,data,expected):
        p=blobs/('mutation_'+str(id));p.write_bytes(data); entries=dict(files)
        entries[key]=dict(path='inputs/'+p.name,sha256=sha(data))
        check(id,stage,manifest('negative_'+str(id),entries),expected)
    altered(15,'state_108','state_before',st[:-8],'STATE_108_LENGTH')
    entries=dict(files);del entries['fcl'];check(16,'fcl_85',manifest('negative_16',entries),'MISSING_FCL')
    raw=strict_json((blobs/'fcl.json').read_bytes());raw['pairs']=raw['pairs'][:-1]
    altered(17,'fcl_85','fcl',object_bytes(raw),'FCL_85_COUNT')
    old=dict(files);p=blobs/'changed_shape';p.write_text('changed external payload');old['terminal_shape']=dict(path='inputs/'+p.name,sha256=sha(p.read_bytes()))
    check(18,'terminal_set',manifest('negative_18',old),'TERMINAL_PIN')
    check('REPEAT','state_108',base,'ATTEMPT_ALREADY_RESERVED_NO_RETRY')
    check('DOMAIN','state_108',manifest('domain',dict(files,unused=files['model_blob'])),'EVIDENCE_DOMAIN',fixture=False)
    for name,qbad,acc,expected in [('ACTUAL_FINGER_RANGE',q[:7]+[.06],z,'ACTUAL_AXIS_RANGE'),('EQUILIBRIUM_RESIDUAL',q,[1.]+z[1:],'EQUILIBRIUM_RESIDUAL')]:
        fd=dict(**ident,q8=qbad,dq8=z,qacc_warmstart=z,qacc_residual=acc)
        altered(name,'state_108','equilibrium',object_bytes(fd),expected)
    result=dict(scope='synthetic only',cases=cases,passed=sum(x['pass'] for x in cases),total=len(cases))
    (out/'fixture_results.json').write_bytes(object_bytes(result));print(json.dumps(result));return int(result['passed']!=len(cases))
if __name__=='__main__':
    cli=argparse.ArgumentParser();cli.add_argument('out',type=Path);sys.exit(run(cli.parse_args().out))

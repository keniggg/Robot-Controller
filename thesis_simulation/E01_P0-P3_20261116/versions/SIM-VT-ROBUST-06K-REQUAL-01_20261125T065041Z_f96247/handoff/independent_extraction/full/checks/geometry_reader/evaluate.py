"""Evidence validators; all real inputs are governed by the independent bundle digest."""
import csv
import io
import itertools
import math
import struct
from fractions import Fraction
from evidence import basis, strict_json, table, require, sha, write_bytes, object_bytes

def nums(s):
    return [float(v) for v in s.split()]

def numbers(actual, expected, label, tolerance=0.):
    require(len(actual)==len(expected) and all(not isinstance(a,bool) and math.isfinite(a) and
            abs(a-b)<=tolerance for a,b in zip(actual,expected)),label)

def matches(row, expected, label):
    for key,value in expected.items():
        require(row[key]==value,label+':'+key)

def refs():
    rows=table(basis('reference.csv'))
    axes=['q%d_rad'%i for i in range(1,7)]+['left_m','right_m']
    require(len(rows)==247,'REFERENCE_COUNT')
    for i,r in enumerate(rows):
        require(int(r['index'])==i and abs(float(r['time_s'])-.002*i)<1e-15,'REFERENCE_CLOCK')
    return [[float(r[k]) for k in axes] for r in rows]

def read_structure(e):
    frozen=strict_json(basis('structure.json'))
    doc=e.doc('structure')
    fields=doc['fields']
    matches(fields,{'nq':8,'nv':8,'nu':8,'nbody':11,'njnt':8,'nplugin':0,'neq':1,'nmesh':10,
           'dt_s':.002,'gravity_m_s2':[0,0,-9.81],'iterations':100,'solver':2,'integrator':3},'STRUCTURE')
    bodies=doc['body_names']
    require(len(bodies)==11 and len(set(bodies))==11 and bodies[0]=='world','BODY_NAMES')
    require(len(fields['joints'])==len(fields['servos'])==8,'EIGHT_AXES')
    for i,ref in enumerate(frozen['fields']):
        j,a=ref['joint'],ref['actuator']
        jr,ar=fields['joints'][i],fields['servos'][i]
        matches(jr,{'name':j['joint'],'qpos_address':i,'velocity_address':i,
                    'type':3 if j['type']=='hinge' else 2,'limited':1,
                    'joint_actuator_force_limited':1},'JOINT')
        require(bodies[jr['body_id']]==j['parent_body'],'JOINT_BODY')
        for key,refkey in [('range','model_range'),('axis','axis'),('joint_actuator_force_range','joint_axis_force_range')]:
            numbers(jr[key],nums(j[refkey]),'JOINT_'+key)
        kp,kv=float(a['kp']),float(a['kv'])
        matches(ar,{'name':a['name'],'joint_id':i,'transmission':0,'dynamic_type':0,'gain_type':0,'bias_type':1,'control_limited':1,'force_limited':1},'ACTUATOR')
        for key,exp in [('control_range',nums(a['ctrlrange'])),('force_range',nums(a['forcerange'])),
                        ('gain_parameters',[kp]+[0.]*9),('bias_parameters',[0.,-kp,-kv]+[0.]*7)]:
            numbers(ar[key],exp,'SERVO_'+key)
    equalities=fields['equalities']
    require(len(equalities)==1,'EQUALITY_COUNT')
    matches(equalities[0],dict(name=frozen['equality']['name'],type=2,obj1=6,obj2=7,active_at_reset=1),'FINGER_EQUALITY')
    numbers(equalities[0]['data'][:5],nums(frozen['equality']['polycoef']),'FINGER_COEFFICIENT')
    numbers(equalities[0]['solref'],nums(frozen['equality']['solref']),'EQUALITY_SOLREF')
    cam=doc['fixed_camera']; cr=frozen['camera']['mjcf_record']
    matches(cam,dict(name=cr['name'],body='Link6',mode=0,resolution=list(map(int,cr['resolution'].split()))),'CAMERA')
    numbers(cam['pos'],nums(cr['pos']),'CAMERA_POS',1e-12)
    q=nums(cr['quat'])
    if sum(a*b for a,b in zip(cam['quat'],q))<0:q=[-x for x in q]
    numbers(cam['quat'],q,'CAMERA_QUAT',1e-12)
    require(doc['excluded_bodies']==[['world','Link1']],'CONTACT_EXCLUSIONS')
    meshes=fields['meshes']; exp_mesh=table(basis('meshes.csv'))
    require(len(meshes)==10 and len({m['name'] for m in meshes})==10,'MESH_COUNT')
    for m,r in zip(meshes,exp_mesh):
        require(m['name']==r['mesh'] and m['faces']==int(r['triangles']) and m['vertices']>=3,'MESH_BINDING')
    gs=fields['geometries']; require(len(gs)==fields['ngeom_render_and_collision']==len(frozen['geom_records']),'GEOM_COUNT')
    active=[]
    for g,r in zip(gs,frozen['geom_records']):
        a=r['at']; is_mesh='mesh' in a
        # The frozen MJCF uses mesh inference, explicit boxes and an unnamed default sphere.
        # Reject any other primitive until its type and dimensions have a defined comparison.
        source_type=a.get('type','mesh' if is_mesh else 'sphere')
        mj_type={'mesh':7,'box':6,'sphere':2}[source_type]
        require(is_mesh==(source_type=='mesh'),'GEOM_RESOURCE')
        matches(g,dict(contype=int(a.get('contype',1)),conaffinity=int(a.get('conaffinity',1)),
                       type=mj_type),'GEOM_MASK_TYPE')
        name=meshes[g['resource']]['name'] if is_mesh else g['name']
        body=next((name for kind,name in reversed(r['parents']) if kind=='body'),'world')
        require(name==a.get('mesh',a.get('name')) and bodies[g['body']]==body,'GEOM_BINDING')
        if not is_mesh:
            numbers(g['pos_m'],nums(a.get('pos','0 0 0')),'BOX_POS')
            sizes=nums(a['size'])
            require(len(sizes)=={'box':3,'sphere':1}[source_type],'PRIMITIVE_SIZE_DIMENSION')
            numbers(g['size_m'],sizes+[0.]*(3-len(sizes)),'PRIMITIVE_SIZE')
        if g['contype'] or g['conaffinity']:active.append((name,body))
    require([a for a,b in active]==frozen['collision_geometries'],'ACTIVE_GEOMETRY_ORDER')
    if e.m['mode']=='new_model':
        from mesh_frames import validate_frames,native_meshes
        validate_frames(doc['body_frames']);native_meshes(e,fields)
    return active

def geometry(e):
    active=read_structure(e)
    rows=table(basis('pairs.csv')); classes={}
    require(len(rows)==136,'PAIR_COUNT')
    for (i,j),r in zip(itertools.combinations(range(17),2),rows):
        require((int(r['i']),int(r['j']))==(i,j) and (r['a'],r['body_a'])==active[i] and
                (r['b'],r['body_b'])==active[j],'PAIR_GEOMETRY')
        cls=r['relation']; classes[cls]=classes.get(cls,0)+1
    require(classes==dict(archived_SRDF_disable_collisions=29,must_check=85,
            fixed_base_to_its_mount=1,stationary_environment_pair=21),'PAIR_CLASSES')
    return classes

def state(e):
    eq=e.doc('equilibrium')
    q=eq['q8'];warm=eq['qacc_warmstart'];v=eq['dq8']
    require(len(q)==len(warm)==len(v)==8 and all(math.isfinite(x) for x in [*q,*v,*warm]),'STATE_VECTOR')
    require(v==[0.]*8 and warm==[0.]*8,'ZERO_INITIAL_VELOCITY_WARMSTART')
    residual=eq['qacc_residual']
    require(len(residual)==8 and all(type(a) in (int,float) and math.isfinite(a) for a in residual) and
            max(map(abs,residual))<1e-8,'EQUILIBRIUM_RESIDUAL')
    axes=strict_json(basis('structure.json'))['fields']
    ranges=[nums(r['joint']['model_range']) for r in axes]
    require(all(lo<=value<=hi for (lo,hi),value in zip(ranges,q)),'ACTUAL_AXIS_RANGE')
    ref=refs()[0]
    require(ref[6:]==[-.02499,.02499],'REFERENCE_FINGERS')
    expected=struct.pack('<108d',0.,*q,*v,*warm,*ref,*([0.]*74),1.)
    before=e.bytes('state_before');after=e.bytes('state_after')
    require(len(before)==len(after)==864,'STATE_108_LENGTH')
    require(expected==before==after,'STATE_108_BITS')
    idn=e.doc('state_native')
    require(idn['state_spec']==8191 and idn['state_size']==108 and idn['time_before']==idn['time_after']==0 and
            idn['state_before_sha256']==sha(before) and idn['state_after_sha256']==sha(after) and
            all(isinstance(idn[k],str) and idn[k] for k in ('model_object','data_object','process_instance')),'STATE_NATIVE_LINK')
    return dict(slots=108,sha256=sha(before),actual_fingers_m=q[6:],row0_ctrl_m=ref[6:])

def checked_pairs():
    return [(int(r['i']),int(r['j'])) for r in table(basis('pairs.csv')) if r['relation']=='must_check']

def fcl(e):
    s=state(e)
    if e.m['mode']=='new_model':geometry(e)
    native=e.doc('state_native'); doc=e.doc('fcl')
    for key in ('process_instance','model_object','data_object','state_before_sha256','state_after_sha256'):
        require(doc[key]==native[key],'FCL_STATE_BINDING')
    if e.m['mode']=='new_model':
        require(doc['mapped_library_sha256']==sha(e.bytes('native_capture_library')),'FCL_MAPPED_LIBRARY')
    require(doc['core_sha256']==sha(basis('same_state.cpp')),'FCL_SOURCE_BINDING')
    rows=doc['pairs']
    require(len(rows)==85,'FCL_85_COUNT')
    for (i,j),r in zip(checked_pairs(),rows):
        require((r['i'],r['j'])==(i,j) and r['collision'] is False and
                math.isfinite(r['clearance_m']) and r['clearance_m']>0,'FCL_PAIR_OR_CLEARANCE')
    return dict(state_sha256=s['sha256'],pairs=85,minimum_m=min(r['clearance_m'] for r in rows))

def terminal(e):
    kernel=e.doc('terminal_kernel'); tree=e.doc('terminal')
    require(tree['kernel_sha256']==sha(e.bytes('terminal_kernel')) and tree['shape_sha256']==sha(e.bytes('terminal_shape')),'TERMINAL_PIN')
    if e.m['mode']=='new_model':
        for name in ('oracle_binary','coefficient_bounds','native_fp_transfer','direct_metric','strip5_domain'):
            require(kernel['dependencies'][name]==sha(e.bytes(name)),'TERMINAL_KERNEL_DEPENDENCY:'+name)
        shape=e.doc('terminal_shape')
        require(len(shape['center'])==len(shape['scale'])==24 and len(shape['P'])==24 and
                all(math.isfinite(x) for x in shape['center']) and all(math.isfinite(x) and x>0 for x in shape['scale']),'SHAPE_DIMENSIONS')
        G=[[Fraction(x) for x in row] for row in shape['P']]
        require(all(len(row)==24 for row in G) and G==[list(row) for row in zip(*G)],'SHAPE_SYMMETRY')
        for n in range(24):
            p=G[n][n];require(p>0,'SHAPE_POSITIVE_DEFINITE')
            for i in range(n+1,24):
                for j in range(n+1,24):G[i][j]-=G[i][n]*G[n][j]/p
    if e.m['mode']=='new_model':
        from r32_native_replay import run
        sub=e.dest/'native_r32_replay';sub.mkdir()
        for logical,rel in {'native_summary':'strip5_branch_bound/full_inclusion.json','native_tree':'strip5_branch_bound/correlated_real_tree.json',
              'direct_metric':'strip5_branch_bound/direct_metric_certificate.json','native_fp_transfer':'implicitfast_error/native_transfer.json',
              'native_oracle':'strip5_branch_bound/oracle_build.json','native_cells':'strip5_branch_bound/strip5_cells.csv',
              'coefficient_bounds':'roundoff_joint_bounds/joint_coefficient_error.json','strip5_domain':'terminal_invariance/strip5_full_domain.json'}.items():
            p=sub/rel;p.parent.mkdir(parents=True,exist_ok=True);write_bytes(p,e.bytes(logical))
        proof=run(sub,e.model,sha(e.bytes('oracle_binary')))
        require(proof['checked_leaves']==32 and proof['checked_cells']==63,'NATIVE_R32_COVER')
    require(kernel['scope']=='strip5_native_full_warmstart' and kernel['radius_den']==32,'TERMINAL_SCOPE')
    radius=Fraction(1,32); Q=Fraction
    rho,gain,rw,rp=[Q(kernel[k]) for k in ['rho_schur','direct_gain','roundoff_W','roundoff_P']]
    require(0<=rho<1 and 0<=gain<1 and min(rw,rp)>=0,'TERMINAL_KERNEL_BOUND')
    leaves=[]; visited=set(); nodes=tree['nodes']; index={c['id']:c for c in nodes}
    require(len(nodes)==len(index)==63,'TERMINAL_NODE_COUNT')
    def visit(cid,parent,region):
        require(cid not in visited,'TERMINAL_REPEATED_NODE')
        visited.add(cid); c=index[cid]
        require(c['parent']==parent and c['region']==region,'TERMINAL_PARTITION')
        real=Q(c['cost_W_upper']); res=Q(c['residual_P_upper'])
        cap=(1-rho*rho)*radius*radius
        slack=cap-real-rw*rw
        require(real>=0 and res>=0 and slack>=0 and slack*slack>=4*real*rw*rw and
                gain*radius+res+rp<=radius,'TERMINAL_INCLUSION')
        if not c['children']:
            leaves.append(cid); return
        axis,cut=c['axis'],c['cut']
        require(axis in (0,1) and len(c['children'])==2 and region[axis][0]<cut<region[axis][1],'TERMINAL_CUT')
        for k,child in enumerate(c['children']):
            region2=[list(pair) for pair in region];region2[axis][1-k]=cut
            visit(child,cid,region2)
    visit(tree['root'],None,[[-1.,1.],[-1.,1.]])
    require(len(visited)==63 and len(leaves)==32,'TERMINAL_LEAF_COUNT')
    return dict(exact_rational_budget_checks=63,leaves=len(leaves),radius_den=32,unresolved=0,
                scope='conditional on independently reviewed shape, per-cell outward bounds and native coefficient transfer')

def evaluate(stage,e):
    if stage=='model_structure':return dict(active_geometries=read_structure(e),axes=8)
    if stage=='geometry_136':return geometry(e)
    if stage=='state_108':return state(e)
    if stage=='fcl_85':return fcl(e)
    if stage=='terminal_set':return terminal(e)
    from branches import compute
    return compute(stage,e)

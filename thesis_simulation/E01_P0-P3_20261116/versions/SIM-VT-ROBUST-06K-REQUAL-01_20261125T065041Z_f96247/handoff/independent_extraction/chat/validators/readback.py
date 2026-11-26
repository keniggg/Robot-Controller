"""Offline interpretation of one completed MJB-only capture. Never loads a model."""
import csv,hashlib,itertools,json,os,struct,sys,xml.etree.ElementTree as ET
from pathlib import Path
from collections import Counter
import numpy as np
R=Path(__file__).resolve().parent;B=R/'basis'
def require(ok,n):
    if not ok:raise ValueError(n)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_bytes())
def save(p,obj):p.write_text(json.dumps(obj,allow_nan=False,ensure_ascii=False,indent=2)+'\n')
def table(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def writecsv(p,rows):
    with p.open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def nums(s):return list(map(float,s.split()))
def main(o):
    req=read(o/'request.json');native=read(o/'native_runtime.json');raw=read(o/'raw_model.json');counts=read(o/'call_counts.json');fields=read(o/'compiled_fields.json');frames=read(o/'structure_frames.json');basis=read(B/'structure.json');docs=read(B/'structural_frames.json');proto=read(R/'static_probe_identity.json')
    require(counts['normal_exit'] and native['all_clear'] and native['actual_time_after']==0,'completion')
    maps=(o/'process.maps').read_text().splitlines();runtime={}
    for line in maps:
        ss=line.split(None,5)
        if len(ss)<6 or not ss[5].startswith('/'):continue
        p=Path(ss[5]).resolve()
        if p.is_file():runtime[str(p)]=sha(p)
    require(all(any(h==loaded for loaded in runtime.values()) for h in proto['linked_dependencies'].values()),'ELF runtime maps')
    require(req['observer_sha256'] in runtime.values(),'capture executable absent from maps')
    save(o/'runtime_hashes.json',runtime)
    doc=dict(frames,fields=fields);save(o/'structure.json',doc)
    n=read(B/'build_receipt.json');model=req['new_mjb_sha256'];time_sha=sha(o/'state_before.bin');initial=(B/'initial.bin').read_bytes()
    for name in ['state_before.bin','state_after.bin','restored.bin']:require((o/name).read_bytes()==initial,'state readback '+name)
    before=np.frombuffer(initial,dtype='<f8');after=np.fromfile(o/'evaluation_after_forward.bin',dtype='<f8');different=np.flatnonzero(before.view('u8')!=after.view('u8')).tolist()
    slots=table(B/'historical_slots.csv');checkslots=[]
    for i,r in enumerate(slots):
        a=initial[i*8:i*8+8].hex();sibling=after[i:i+1].tobytes().hex()
        require(int(r['index0'])==i and a==r['source_bits_little_endian'],'slot identity')
        checkslots.append(dict(index=i,component=r['field'],component_index=r['field_index'],old_bits=r['source_bits_little_endian'],restored_bits=a,post_fcl_bits=(o/'state_after.bin').read_bytes()[8*i:8*i+8].hex(),sibling_bits=sibling,previous_sibling_bits=r['evaluation_after_forward_bits_little_endian']))
    require(different==list(range(17,25)),'sibling changed more than original warmstart')
    writecsv(o/'state_slots.csv',checkslots)
    residual=raw['eval']['qacc'];ve=raw['eval'];eq=dict(q8=native['actual_qpos'],dq8=native['actual_qvel'],qacc_warmstart=before[17:25].tolist(),qacc_residual=residual,residual_norm_inf=max(map(abs,residual)),method='load prior 108 exact binary64 slots; independently evaluate frozen equilibrium under reconstructed model on sibling',sibling_changed_slots=different)
    save(o/'equilibrium.json',eq)
    common=dict(process_instance=counts['events_sha256'],model_object=native['model_object'],data_object=native['data_object'],state_before_sha256=time_sha,state_after_sha256=sha(o/'state_after.bin'),model_sha256=model)
    save(o/'state_native.json',dict(common,state_size=108,state_spec=8191,time_before=before[0],time_after=native['actual_time_after'],private_ctrl_entries_written=8,external_dispatched=0))
    meshes=fields['meshes'];geoms=fields['geometries'];active=[];arrays={}
    for i,r in enumerate(meshes):
        name=r['name'];v=np.fromfile(o/('mesh_v_'+name+'.bin'),dtype='<f4').reshape((r['vertices'],3));t=np.fromfile(o/('mesh_f_'+name+'.bin'),dtype='<i4').reshape((r['faces'],3));require(t.min()>=0 and t.max()<len(v),'mesh range');arrays['v_'+name]=v;arrays['f_'+name]=t
    np.savez_compressed(o/'mesh_arrays.npz',**arrays)
    geometry_hash=hashlib.sha256();geometry_hash.update(struct.pack('<i',17));world_rows=[]
    for gi,g in enumerate(geoms):
        if not (g['contype'] or g['conaffinity']):continue
        name=meshes[g['resource']]['name'] if g['type']==7 else g['name']
        active.append((name,frames['body_names'][g['body']],g['body']))
        if g['type']==7:
            v=arrays['v_'+name];t=arrays['f_'+name];geometry_hash.update(struct.pack('<ii',len(v),len(t)));geometry_hash.update(v.astype('<f8').tobytes());geometry_hash.update(t.tobytes())
        else:
            require(g['type']==6,'actual box type');geometry_hash.update(struct.pack('<i3d',0,*(2*v for v in g['size_m'])))
        world_rows.append(dict(name=name,geom_id=gi,body=frames['body_names'][g['body']],body_id=g['body'],world_position=raw['eval']['geom_xpos'][gi],world_rotation=raw['eval']['geom_xmat'][gi],geom_local_position=g['pos_m'],geom_local_quaternion=g['quat']))
    shapes_digest=geometry_hash.hexdigest();require(shapes_digest==n['shapes_sha256'],'frozen full geometry stream')
    save(o/'geometry_identity.json',dict(compiled_shapes_sha256=shapes_digest,history_geometry_stream=n['shapes_sha256'],order_and_frames=world_rows))
    readback=table(o/'fcl_native.csv');old=table(B/'historical_fcl.csv');known={(int(r['i']),int(r['j'])):r for r in old}
    roster=table(B/'pairs.csv')
    srdf={frozenset([x.get('link1'),x.get('link2')]):x.get('reason') for x in ET.parse(B/'frozen_srdf.txt').iterfind('disable_collisions')}
    classes=Counter();actual=[];must=[]
    for (i,j),rr in zip(itertools.combinations(range(len(active)),2),roster):
        a,b,ba,bb=active[i][0],active[j][0],active[i][1],active[j][1];p=frozenset([a,b]);isfix=lambda k:raw['body_weldid'][active[k][2]]==0
        require((rr['i'],rr['j'],rr['a'],rr['b'],rr['body_a'],rr['body_b'])==(str(i),str(j),a,b,ba,bb),'frozen pair identity')
        if p in srdf:cls='archived_SRDF_disable_collisions';why='SRDF '+srdf[p]
        elif p=={'base_link','fixed_base_mount_geom'} and isfix(i) and isfix(j):cls='fixed_base_to_its_mount';why='frozen fixed-base / named mount contract, world weld verified'
        elif i>=10 and j>=10 and isfix(i) and isfix(j):cls='stationary_environment_pair';why='two stationary environment shapes; both welded to world'
        else:cls='must_check';why='all remaining pairs retained'
        require(cls==rr['relation'],'actual pair class differs '+str((i,j)));classes[cls]+=1
        if cls=='must_check':must.append((i,j))
        actual.append(dict(i=i,j=j,a=a,b=b,body_a=ba,body_b=bb,relation=cls,rule_basis=why,archived_basis=rr['rule_basis'],model_sha256=model,state_sha256=time_sha))
    require(len(actual)==136 and len(must)==len(readback)==85,'136/85 coverage')
    writecsv(o/'geometry_136.csv',actual)
    fcl=[];fcsv=[];same=0
    for pair,r in zip(must,readback):
        i,j=pair;h=known[pair];v=float(r['clearance_m']);require((int(r['i']),int(r['j']))==pair and r['collision']=='0' and np.isfinite(v) and v>0,'positive FCL')
        match=struct.pack('<d',v)==struct.pack('<d',float(h['current_m']));same+=match
        fcl.append(dict(i=i,j=j,collision=False,clearance_m=v))
        fcsv.append(dict(i=i,j=j,a=active[i][0],b=active[j][0],old_fcl_m=h['current_m'],new_fcl_m=v,delta_m=v-float(h['current_m']),identical_binary64=match,collision=False,model_sha256=model,state_sha256=time_sha))
    writecsv(o/'fcl_85.csv',fcsv)
    save(o/'fcl.json',dict(common,pairs=fcl,mapped_library_sha256=req['observer_sha256'],native_fcl_sha256=next(h for p,h in runtime.items() if Path(p).name.startswith('libfcl.so')),core_sha256=proto['observation_core']))
    hist=read(B/'historical_abi.json');hc=read(B/'historical_dynamics.json');comp=[]
    def cmp(name,actual,expected,source,unit='',tol=0.0):
        if expected is None:ok=None;err=None
        elif isinstance(actual,str) or isinstance(actual,bool):ok=actual==expected;err=None
        else:
            a=np.asarray(actual);b=np.asarray(expected);ok=a.shape==b.shape and np.allclose(a,b,rtol=0,atol=tol);err=float(np.max(abs(a.astype(float)-b.astype(float)))) if a.size and a.shape==b.shape else None
        comp.append(dict(field=name,new=json.dumps(actual,separators=(',',':')),expected=json.dumps(expected,separators=(',',':')),comparison_source=source,unit=unit,tolerance=tol,max_abs_diff=err,status='NO_ORIGINAL_NUMERIC_BYTES' if ok is None else ('MATCH' if ok else 'MISMATCH')))
    for key,oldval in hist.items():
        if key in raw:cmp('model.'+key,raw[key],oldval,'06F/model_abi.json (archived numeric arrays)')
    bids=[int(v) for v in raw['jnt_bodyid']];e_names=dict(pos='body_pos',quat='body_quat',ipos='body_ipos',iquat='body_iquat',mass='body_mass',inertia='body_inertia')
    compare_dyn={k:[raw[t][i] for i in bids] for k,t in e_names.items()};compare_dyn.update(parent=[int(raw['body_parentid'][i])-1 for i in bids],jnt_body=raw['jnt_bodyid'],axis=raw['jnt_axis'],q0=raw['qpos0'],gravity=raw['option']['gravity'],gains=[a[0] for a in raw['actuator_gainprm']],damps=[-a[2] for a in raw['actuator_biasprm']],effort=raw['actuator_forcerange'],center=native['actual_qpos'],reference=native['restored_ctrl'],eq_solimp=raw['eq_solimp'],eq_solref=raw['eq_solref'],diag=ve['efc_diagApprox'][0],meaninertia=raw['meaninertia'])
    for k in ('timestep','solver','iterations','ls_iterations','tolerance'):compare_dyn[k]=raw['option'][k]
    for k,v in compare_dyn.items():cmp('dynamics.'+k,v,hc[k],'06E/compiled.json (archived numeric values)')
    save(o/'matched_06E_dynamics.json',dict(compare_dyn,new_mjb_sha256=model))
    for k,v in [('nq',8),('nv',8),('nu',8),('njnt',8),('nbody',11),('neq',1),('nplugin',0),('nmesh',10),('ngeom',len(basis['geom_records']))]:cmp('count.'+k,raw[k],v,'06K frozen structure')
    for key in ('ncon','nefc'):cmp('evaluated.'+key,ve[key],{'ncon':0,'nefc':1}[key],'historical equilibrium domain')
    for i,(j,a,v) in enumerate(zip(fields['joints'],fields['servos'],basis['fields'])):
        b=v['joint'];ar=v['actuator'];unit=b['unit'];k='axis%d.'%(i+1)
        for s,actualv,expect in [('name',j['name'],b['joint']),('servo',a['name'],ar['name']),('body',frames['body_names'][j['body_id']],b['parent_body']),('axis',j['axis'],nums(b['axis'])),('joint_range',j['range'],nums(b['model_range'])),('ctrl_range',a['control_range'],nums(ar['ctrlrange'])),('force_range',a['force_range'],nums(ar['forcerange'])),('kp',a['gain_parameters'][0],float(ar['kp'])),('kv',-a['bias_parameters'][2],float(ar['kv']))]:
            cmp(k+s,actualv,expect,'frozen declared joint and actuator',unit if 'range' in s and 'force' not in s else '')
    eqrow=fields['equalities'][0];constraint=basis['equality']
    for k,actualv,exp in [('name',eqrow['name'],constraint['name']),('polycoef',eqrow['data'][:5],nums(constraint['polycoef'])),('solref',eqrow['solref'],nums(constraint['solref']))]:
        cmp('equality.'+k,actualv,exp,'frozen joint equality')
    camera=basis['camera']['mjcf_record']
    for key in ['name','pos','quat','resolution']:
        cmp('camera.'+key,frames['fixed_camera'][key],camera[key] if key=='name' else nums(camera[key]),'frozen installed camera',tol=1e-12)
    for i,(g,decl) in enumerate(zip(geoms,basis['geom_records'])):
        a=decl['at'];gn='geom.%d.'%i
        for k in ('contype','conaffinity'):cmp(gn+k,g[k],int(a.get(k,1)),'scene XML declared or SDK default')
        declared_type=a.get('type','sphere')
        cmp(gn+'type',g['type'],{'mesh':7,'box':6,'sphere':2}[declared_type],'frozen XML or default sphere')
        if 'size' in a:
            units=nums(a['size'])
            if declared_type=='sphere':
                require(len(units)==1,'sphere radius shape');units=units+[0.,0.]
            cmp(gn+'size',g['size_m'],units,'frozen '+declared_type+' size with SDK storage layout','m')
        for field,base,unit in [('friction','friction',''),('pos','pos_m','m'),('quat','quat',''),('solref','solref',''),('solimp','solimp',''),('gap','gap_m','m'),('margin','margin_m','m')]:
            if field not in a:continue
            if field in ('pos','quat') and 'mesh' in a:continue
            exp=nums(a[field]);cmp(gn+field,g[base],exp[0] if field in ('gap','margin') else exp,'declared scene',unit,1e-12)
    cmp('collision_mesh_stream.sha256',shapes_digest,n['shapes_sha256'],'06F/geometry original packed stream, all triangle vertices and topology')
    cmp('MJB SHA-256',model,'d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645','historical digest only (previous MJB bytes unavailable)')
    # Report measured compiled arrays for which the historical compiled byte stream was unavailable.
    for i,g in enumerate(geoms):
        for k in ('quat','pos_m','size_m','friction','solref','solimp','margin_m','gap_m'):
            cmp('compiled_geom.%d.%s'%(i,k),g[k],None,'historical original compiled field bytes unavailable; fresh raw value')
    for k in ('ls_tolerance','disableflags','enableflags','jacobian','cone','impratio'):
        cmp('option.'+k,raw['option'][k],None,'fresh compiled field; no individual previous value in retained comparison tables')
    writecsv(o/'field_comparison.csv',comp)
    closest=min(fcsv,key=lambda x:x['new_fcl_m']);bad=[x['field'] for x in comp if x['status']=='MISMATCH']
    receipt=dict(status='PASS' if not bad else 'STRUCTURAL_MISMATCH',model_sha256=model,state_sha256=time_sha,actual_slots=108,main_time_s=0,restoration_exact=True,sibling_changed_slots=different,coupled_constraints=1,equilibrium_accel_inf=eq['residual_norm_inf'],all136=len(actual),classes=dict(classes),fcl_pairs=len(fcl),collisions=0,minimum_m=closest['new_fcl_m'],closest_pair=[closest['a'],closest['b']],same_binary64_as_06F=same,total_compared_fields=sum(x['status']!='NO_ORIGINAL_NUMERIC_BYTES' for x in comp),actual_only_fields=sum(x['status']=='NO_ORIGINAL_NUMERIC_BYTES' for x in comp),mismatched_fields=bad,real_counts=counts['entries'])
    save(o/'STATIC_QUALIFICATION.json',receipt)
    require(not bad,'field mismatch '+str(bad))
if __name__=='__main__':main(Path(sys.argv[1]).resolve())

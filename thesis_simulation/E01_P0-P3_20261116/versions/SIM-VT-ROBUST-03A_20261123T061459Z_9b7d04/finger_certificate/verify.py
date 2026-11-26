"""Verify offline distance transfer for independent prismatic links. No MuJoCo or FCL import."""
import csv, gzip, hashlib, itertools, json
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'finger_certificate'
VERSIONS=ROOT.parent
P3=VERSIONS/'SIM-VT-ROBUST-03_20261123T054621Z_30d457'
P2=VERSIONS/'SIM-VT-ROBUST-02_20261123T031125Z_069836'
DIAG=VERSIONS/'SIM-VT-OBSPOSE-03-TRACK-DIAG-01_20261122T103208Z_b1f984'
FIELDS=('world','self','Link7_table','Link7_carton','Link8_table','Link8_carton')
FINGERS={'Link7':'left_finger','Link8':'right_finger'}
FILES={};MANIFEST={}
def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for data in iter(lambda:f.read(1048576),b''): h.update(data)
    return h.hexdigest()
def checked(p):
    version=VERSIONS/p.relative_to(VERSIONS).parts[0]
    if version not in MANIFEST:
        manifest=version/'SHA256SUMS'
        MANIFEST[version]=dict((line.split('  ',1)[1],line.split('  ',1)[0]) for line in manifest.read_text().splitlines() if line.strip())
    actual=digest(p);assert MANIFEST[version][p.relative_to(version).as_posix()]==actual,p
    FILES[str(p)]=actual
    return p
def rjson(p):return json.loads(checked(p).read_text())
def rcsv(p):
    checked(p)
    with (gzip.open(p,'rt',encoding='utf-8-sig') if p.suffix=='.gz' else p.open(encoding='utf-8-sig')) as f:return list(csv.DictReader(f))
def jout(p,v):p.write_text(json.dumps(v,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
def cout(name,rows):
    with (OUT/name).open('w',encoding='utf-8-sig',newline='') as fp:
        w=csv.DictWriter(fp,list(rows[0]));w.writeheader();w.writerows(rows)
def down_mm(bound_mm,cost_m):
    return float(np.nextafter((bound_mm/1000.-cost_m)*1000.,-np.inf))
def up(x):return float(np.nextafter(x,np.inf)) if x else 0.

def main():
    files=rjson(P3/'finger_audit/input_hashes.json')
    def source(key):
        rec=files[key];p=checked(Path(rec['path']));assert rec['sha256']==FILES[str(p)];return p
    xml=ET.parse(source('settled_mjcf')); urdf=ET.parse(source('research_urdf'));srdf=ET.parse(source('original_srdf'))
    actual=json.loads(source('input_128').read_text())
    nominal_check=rjson(P3/'path_binding/path_identity.json')
    cert=rjson(P3/'certificate_binding/certificate_readback.json')
    legs=rjson(P2/'candidate_paths/legs.json')['candidates']['B']
    path=checked(P2/legs['trajectory_path']);assert digest(path)==cert['path_sha256']==nominal_check['path_sha256']==legs['trajectory_sha256']
    boundpath=rjson(P2/'continuous_certificates/final_path_binding.json')['methods']['B']
    assert boundpath['trajectory']['sha256']==digest(path) and boundpath['leg_bounds']==legs['leg_global_index']
    ref=np.load(path)['ref'];finger_nom=ref[0,6:];assert ref.shape==(37617,8) and np.all(ref[:,6:]==finger_nom)
    source8=np.array(actual['qpos'][:8]);delta=source8[6:]-finger_nom;assert np.array_equal(actual['ctrl'][6:],finger_nom)
    tips={k:up(abs(x)) for k,x in zip(FINGERS,delta)}
    real=rjson(P3/'native_fcl/isolated/source_only_actual_native.json')
    assert np.array_equal(source8,np.array(real['native_result']['q8_readback'],dtype=float))
    assert actual['model_sha256']==cert['model_sha256']==digest(source('settled_mjcf'))
    endpoint=json.loads(source('actual_source_native_result').read_text())
    source('native_read_only_source');source('native_read_only_binary')
    links={l.get('name'):l for l in urdf.findall('link')}
    active_links=sorted(l for l,node in links.items() if node.findall('collision'))
    urdfj={j.get('name'):j for j in urdf.findall('joint')}
    children={}
    for j in urdfj.values():
        children.setdefault(j.find('parent').get('link'),[]).append(j.find('child').get('link'))
    bodies={b.get('name'):b for b in xml.findall('.//worldbody//body')}
    local=[]
    for link,jname in FINGERS.items():
        j=urdfj[jname];mb=bodies[link];mj=mb.find('joint')
        ax1=np.fromstring(j.find('axis').get('xyz'),sep=' ');ax2=np.fromstring(mj.get('axis'),sep=' ')
        assert j.get('type')=='prismatic' and mj.get('type')=='slide' and np.array_equal(ax1,ax2) and np.linalg.norm(ax1)==1
        assert j.find('child').get('link')==link and not children.get(link) and not mb.findall('body')
        muc=[g for g in mb.findall('geom') if g.get('contype','1')!='0' or g.get('conaffinity','1')!='0']
        assert len(muc)==1 and muc[0].get('mesh')==link and len(links[link].findall('collision'))==1
        assert j.find('mimic') is None
        local.append(dict(link=link,joint=jname,urdf_parent=j.find('parent').get('link'),unit_axis_joint=ax1.tolist(),prismatic_terminal_urdf=True,prismatic_terminal_mjcf=True,active_mjcf_geometry=muc[0].get('mesh'),fcl_mesh=links[link].find('collision/geometry/mesh').get('filename'),rotation_affected_world=False,local_origin_urdf=j.find('origin').attrib))
    eq=xml.find('.//equality/joint[@name="A_urdf_finger_mimic"]')
    assert eq.get('joint1')=='left_finger' and eq.get('joint2')=='right_finger'
    assert eq.get('polycoef').split()==['0','-1','0','0','0']
    world=sorted(v['id'] for v in endpoint['world_objects'])
    assert world==['carton_work_support','diagnostic_target','observed_support'] and len(active_links)==10
    acm=endpoint['collision_acm_after'];names=acm['names'];M=acm['entries']
    def allowed(a,b):
        return a in names and b in names and M[names.index(a)][names.index(b)]=='true'
    rs={frozenset((a.get('link1'),a.get('link2'))) for a in srdf.findall('disable_collisions')}
    observed_pairs={frozenset((i['a'],i['b'])) for k in ('world_pair_distances','self_pair_distances') for i in endpoint[k]}
    rows=[]
    for kind,pairs in [('world',itertools.product(active_links,world)),('self',itertools.combinations(active_links,2))]:
        for a,b in pairs:
            acm_excluded=allowed(a,b);pair=frozenset((a,b));observed=pair in observed_pairs
            assert observed!=acm_excluded,(a,b,observed,acm_excluded)
            origin='SRDF' if kind=='self' and pair in rs else ('FIXED_FIXTURE_CONTRACT' if pair=={'base_link','observed_support'} else None)
            assert bool(origin)==acm_excluded
            rows.append(dict(kind=kind,a=a,b=b,source_acm='EXCLUDED' if acm_excluded else 'ACTIVE',exclusion=origin,
                historical_source_pair_present=observed,delta_a_um=tips.get(a,0.)*1e6,delta_b_um=tips.get(b,0.)*1e6,
                max_pair_change_um=up(tips.get(a,0.)+tips.get(b,0.))*1e6))
    assert sum(x['source_acm']=='ACTIVE' and x['kind']=='world' for x in rows)==29
    assert sum(x['source_acm']=='ACTIVE' and x['kind']=='self' for x in rows)==16
    assert allowed('Link7','Link8')
    active_cost=[up(max(x['max_pair_change_um'] for x in rows if x['kind']==k and x['source_acm']=='ACTIVE')*1e-6) for k in ['world','self']]
    cost=np.array(active_cost+[tips['Link7'],tips['Link7'],tips['Link8'],tips['Link8']])
    cout('pairs.csv',rows)
    # Confirm all 64 corners are precisely the Cartesian products of the actual frozen joint bounds.
    es=np.load(checked(P2/'error_sets/sets.npz'))
    assert np.array_equal(es['e6'].min(0),es['lo']) and np.array_equal(es['e6'].max(0),es['hi'])
    pts=list(itertools.product(*zip(es['lo'],es['hi'])))
    assert set(map(tuple,pts))==set(map(tuple,es['corners'])) and len(pts)==64
    assert cert['checked_two_legs_space_time_partition'] and cert['positive_unresolved_cells']==0 and cert['audit_mass_by_leg']==[1.,1.]
    direct=rcsv(P2/'continuous_certificates/precision_B/signed_box/positive_leaves.csv.gz')
    frontier=rcsv(P2/'collision_analysis/precision_frontier_B.csv.gz')
    observed_by_leg=np.zeros((2,6))+np.inf
    for group,rs0 in [('direct',direct),('frontier',frontier)]:
        for row in rs0:
            l=int(row['leg'])
            obs=[float(row['lower_'+f] if group=='direct' else row['final_'+f+'_m']) for f in FIELDS]
            observed_by_leg[l]=np.minimum(observed_by_leg[l],obs)
    assert np.allclose(observed_by_leg.min(0)*1000,cert['transfer_signed_box_lower_mm'],rtol=0,atol=1e-12)
    finite_rows=rcsv(P3/'certificate_binding/six_field_bounds.csv')
    transferred=[]
    def add(scope,set_id,bmm):
        for field,b,h in zip(FIELDS,bmm,cost):
            transferred.append(dict(scope=scope,arm_error_set=set_id,field=field,fixed_nominal_lower_mm=b,additional_finger_loss_um=h*1e6,transferred_lower_mm=down_mm(b,h),
                positive=down_mm(b,h)>0,finger_domain='fixed_source_delta or coordinatewise |delta(t)|<=|source_delta|; conditional only'))
    for row in finite_rows:
        for key in ['unchanged','transition','full_path']:add(key,row['error_set'],[float(row[key+'_'+f+'_mm']) for f in FIELDS])
    for l,lb in enumerate(observed_by_leg):add('new_leg_'+str(l),'signed_box',lb*1000)
    cout('conditioned_bounds.csv',transferred)
    assert all(x['positive'] for x in transferred)
    # Use identical source arm on two archived native observations. Do not treat the reference first row as source q8.
    stations=rcsv(P3/'path_binding/historical_stations.csv')
    a=next(x for x in stations if x['point']=='physical_settled_start')
    n=next(x for x in stations if x['point']=='move_via')
    an=np.array(json.loads(a['q8_native_units']));nn=np.array(json.loads(n['q8_native_units']))
    assert np.array_equal(an,source8) and np.array_equal(nn[:6],an[:6]) and np.array_equal(nn[6:],finger_nom)
    sample=[]
    for f,h in zip(FIELDS,cost):
        a_mm=float(a[f+'_mm']);n_mm=float(n[f+'_mm']);actual_change_um=(a_mm-n_mm)*1000.
        assert abs(actual_change_um)<h*1e6+1e-9
        sample.append(dict(field=f,nominal_fcl_mm=n_mm,measured_fcl_mm=a_mm,observed_signed_change_um=actual_change_um,analytic_abs_bound_um=h*1e6,source='two archived native FCL records; same six-axis source state'))
    cout('source_check.csv',sample)
    # This one previous source stopped on the route. Its historical range is descriptive only.
    hist=np.load(checked(DIAG/'tracking/joint_feedback.npz'))
    mask=hist['local_step']>0
    history=hist['q_native'][mask,6:]-hist['ctrl'][mask,6:]
    assert len(history)==22835 and np.array_equal(hist['error'][mask,6:],history)
    histmin, histmax=history.min(0)*1e6,history.max(0)*1e6
    independent_mechanical_halfwidth_m=np.array([max(abs(float(urdfj[j].find('limit').get(k))-q) for k in ('lower','upper')) for j,q in zip(FINGERS.values(),finger_nom)])
    assert np.array_equal(independent_mechanical_halfwidth_m,[.025,.025])
    signed=dict((x['field'],x['transferred_lower_mm']) for x in transferred if x['scope']=='full_path' and x['arm_error_set']=='signed_box')
    weakest=min(x['transferred_lower_mm'] for x in transferred if x['scope']=='full_path')
    plan=[
        dict(query_set='source',poses=['source measured q6; exact two q8 variants from source_check.csv'],finger_corners='source nominal and actual',arm_offsets='source actual',report='native q8 readback; all active pairs; world/ self/ four dedicated minima; compare historical source',purpose='eight-slot identity'),
        dict(query_set='stations',poses=['initial reference','handoff end','VIA junction','A','W','B','minimum-witness centres from each leg','inherited critical witness'],finger_corners='fixed proof reference and four corners of predeclared independent interval',arm_offsets='nominal and original 64 signed-box corners; include limiting interior original arm error/time cells',report='per-query model, fixture, transforms, q8 binary64, limits, all contacts and distances, step stamp',purpose='check correct joint/axis/mesh and finite domain'),
        dict(query_set='continuous',poses=['both new legs and inherited prefix/suffix'],finger_corners='partition validated finger envelope jointly, credit Hausdorff/Lipschitz radius for full finger cells and between samples',arm_offsets='preserve six-axis space-time continuous proof and 1 ms reserve',report='cover all original non-exempt pairs and full cells, distinguish zero positive-unresolved vs optional precision shortfall',purpose='new continuous combined certificate if a justified finger domain exists')]
    jout(OUT/'planned_native_queries.json',dict(status='PROPOSED_ONLY',motion_permit=False,new_queries_run_by_this_script=0,native_readonly_source=files['native_read_only_source'],plan=plan))
    summary=dict(status='PARTIAL',archive_conditions='verified conditional lower bound',source_same_q6_nominal_and_measured_historical_verified=True,method='B',method_ref_sha256=digest(path),model_sha256=cert['model_sha256'],model_bodies=local,world_objects_fixed_in_planning_scene=world,static_carton_assumption='PlanningScene frozen transform; MuJoCo carton has a free joint, physical motion is outside this transfer',physical_source_state={'q8':source8.tolist(),'step':actual['source_step'],'sim_t_s':actual['simulation_time_s']},fixed_nominal_fingers_m=finger_nom.tolist(),source_signed_offsets_um=(delta*1e6).tolist(),unit_axis_displacement_norm_bounds_um=[tips[l]*1e6 for l in FINGERS],generic_two_moving_bodies_sum_um=up(sum(tips.values()))*1e6,active_world_self_max_microns=list(cost[:2]*1e6),scope='exact frozen delta / coordinatewise envelope only; no evidence that future route holds this finger bound',conditional_box_m=[[-x,x] for x in tips.values()],hypothetical_mechanical_only_max_deviation_mm=(independent_mechanical_halfwidth_m*1000).tolist(),mechanical_domain_world_bound_mm=cert['whole_signed_box_lower_mm'][0]-1000*max(independent_mechanical_halfwidth_m),source_pairs=dict(world_active=29,self_active=16,self_original_exempt=29,fixture_exempt=1,world_world_not_requested=3),signed_box_transferred_full_path_mm=signed,lowest_all_separate_sets_mm=weakest,nominal_full_trajectory_rows=len(ref),inherited_prefix=nominal_check['prefix_rows'],inherited_suffix=nominal_check['hold_B_rows'],legs=legs['leg_global_index'],signed_box_corners=len(pts),old_arm_empirical_n=len(es['e6']),original_per_leg_1ms_m=cert['leg_final_one_ms_additive_m'],old_numerical_reserve_m=cert['numerical_reserve_m'],coarse_positive_unresolved=cert['positive_unresolved_cells'],precision_target_unmet=cert['optional_target_unmet_cells'],previous_dynamic_source_finger_error_min_um=histmin.tolist(),previous_dynamic_source_finger_error_max_um=histmax.tolist(),previous_source_groups=1,source_bound_encloses_previous_dynamic_samples=bool(np.all(np.abs(history)<=np.array(list(tips.values())))),verified_full_method_B_dynamic_finger_samples=0,full_joint_finger_path_certificate=False,proposed_static_fcl_plan='finger_certificate/planned_native_queries.json',new_fcl_queries=0,new_integration=0,new_control_writes=0)
    jout(OUT/'summary.json',summary)
    cout('source_hashes.csv',[dict(path=name,sha256=h,index='parent SHA256SUMS') for name,h in FILES.items()])
    return summary,transferred,sample
if __name__=='__main__':main()

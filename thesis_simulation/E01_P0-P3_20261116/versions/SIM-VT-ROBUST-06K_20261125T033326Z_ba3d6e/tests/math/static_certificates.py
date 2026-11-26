"""Static 06K design checks. No MuJoCo bindings, model loading, FCL, or motion.

Usage: python3 static_certificates.py --source <sealed-06J-or-input_snapshot> --out <new-empty-output>.
Only the original 06J manifest is trusted. Existing outputs are never replaced.
"""
import argparse
import collections
import csv
import hashlib
import io
import itertools
import json
import math
import struct
import xml.etree.ElementTree as ET
from fractions import Fraction
from pathlib import Path

J_MANIFEST = '86ab5ce531f16935a72703b555f698e1f44d8ab8bc107cd87fc9a998b6affc47'
C = 'certificate_inputs/'
M = 'model_sources/'
PENDING = 'NOT_RUN_NEW_MODEL'
sha = lambda b: hashlib.sha256(b).hexdigest()


def require(check, name):
    if not check:
        raise ValueError(name)


class Audit:
    def __init__(self, source, out):
        self.source, self.out = source, out
        data = (source/'SHA256SUMS').read_bytes()
        require(sha(data) == J_MANIFEST, '06J manifest hash')
        self.manifest = {path: digest for digest, path in (s.split('  ', 1) for s in data.decode().splitlines())}
        self.used = {}

    def read(self, path):
        data = (self.source/path).read_bytes()
        digest = sha(data)
        require(digest == self.manifest[path], path)
        self.used[path] = {'source': path, 'sha256': digest, 'bytes': len(data)}
        return data

    def rows(self, path):
        return list(csv.DictReader(io.StringIO(self.read(path).decode('utf-8-sig'))))

    def data(self, path):
        return json.loads(self.read(path))

    def write(self, path, data):
        dest = self.out/path
        dest.parent.mkdir(parents=True, exist_ok=True)
        with dest.open('xb') as f:
            f.write(data)

    def table(self, path, rows):
        buf = io.StringIO(newline='')
        w = csv.DictWriter(buf, list(rows[0]), lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
        self.write(path, buf.getvalue().encode())

    def report(self, path, obj):
        self.write(path, (json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False) + '\n').encode())


def geometry(a):
    # Text-only static review. No MuJoCo XML loader.
    xml = ET.fromstring(a.read(M+'qualified_inputs/model.xml'))
    srdf = ET.fromstring(a.read(M+'reference/alicia_original.srdf'))
    contract = a.data(M+'qualified_inputs/scene_contract.json')
    mount = ET.fromstring(contract['mount'])
    model_mount = xml.find("./worldbody/body[@name='fixed_base_mount']")
    require(mount.attrib == model_mount.attrib and mount.find('geom').attrib == model_mount.find('geom').attrib,
            'mount identity in contract')
    veto = {frozenset([r.attrib['link1'],r.attrib['link2']]):r.attrib['reason'] for r in srdf.iter('disable_collisions')}
    geo = []
    def visit(body, owner):
        for child in body:
            if child.tag == 'body':
                visit(child, child.attrib['name'])
            elif child.tag == 'geom' and (int(child.get('contype', '1')) or int(child.get('conaffinity', '1'))):
                geo.append((child.get('mesh') or child.attrib['name'], owner, child.attrib['type']))
    visit(xml.find('worldbody'), 'world')
    require(len(geo) == len(set(g[0] for g in geo)) == 17, 'distinct source geoms')
    pair_rows, required_pairs = [], []
    for i,j in itertools.combinations(range(len(geo)), 2):
        x,bx,tx = geo[i]; y,by,ty = geo[j]
        pair = frozenset([x,y])
        if tx != 'mesh' and ty != 'mesh':
            rule, evidence = 'stationary_environment_pair', 'static mount and boundary boxes'
            require({bx,by} <= {'fixed_base_mount','bench_fixed_boundary'}, 'fixed bodies')
        elif pair == {'base_link','fixed_base_mount_geom'}:
            rule,evidence = 'fixed_base_to_its_mount', 'frozen mount in scene_contract'
        elif pair in veto:
            rule,evidence = 'archived_SRDF_disable_collisions', 'SRDF '+veto[pair]
        elif tx == ty == 'mesh' and bx == by:
            rule,evidence = 'same_rigid_body', 'same XML body'
        else:
            rule,evidence = 'must_check', 'retained by default'
            required_pairs.append((x,y))
        pair_rows.append(dict(i=i,j=j,a=x,b=y,body_a=bx,body_b=by,relation=rule,rule_basis=evidence,
                              source_static='MATCH',compiled_binding=PENDING))
    ref = a.rows(M+'reference/pair_roster.csv')
    require([(str(r['i']),str(r['j']),r['a'],r['b'],r['relation']) for r in pair_rows] ==
            [tuple(r[k] for k in ('i','j','a','b','relation')) for r in ref], 'complete historic pair parity')
    counts = dict(collections.Counter(r['relation'] for r in pair_rows))
    require(counts == {'must_check':85,'stationary_environment_pair':21,'fixed_base_to_its_mount':1,
                       'archived_SRDF_disable_collisions':29}, 'pair counts')
    a.table('geometry_136/pair_classification.csv',pair_rows)
    a.report('geometry_136/receipt.json',dict(source='PASS',compiled=PENDING,active_source_geometries=17,counts=counts,
                                           complete_unordered_pairs=136))
    fcl_old = a.rows(C+'I/same_state_fcl/pair_reference.csv')
    require(required_pairs == [(r['body_a'],r['body_b']) for r in fcl_old], 'FCL pair identity')
    a.table('fcl_85/pair_results.csv',[dict(index=i,geom_a=x,geom_b=y,status=PENDING,distance_m=None,
                                           collision=None,model_sha256=None,before_state_sha256=None,after_state_sha256=None)
                                          for i,(x,y) in enumerate(required_pairs)])
    a.report('fcl_85/receipt.json',dict(status=PENDING,roster_verified=85,queries=0,collisions=None,
             least_distance_m=None,before_state_sha256=None,after_state_sha256=None,
             required='Restore a new independently established 864-byte main state, bind same live model/data and mesh placements; query all 85; compare bytes, clocks and step audit before/after.'))
    return required_pairs


def state(a, freeze, reference, eq):
    slots = a.rows(C+'I/final_elf_preflight/frozen_slots.csv')
    raw = a.read(C+'F/native_launcher_06f/initial.bin')
    require(len(raw) == 864 and raw == bytes.fromhex(freeze['initial_hex']), 'historic state input identity')
    components = [('time',1),('qpos',8),('qvel',8),('qacc_warmstart',8),('ctrl',8),
                  ('qfrc_applied',8),('xfrc_applied',66),('eq_active',1)]
    fields=[(name,i) for name,n in components for i in range(n)]
    require(len(fields)==len(slots)==108, 'layout cardinality')
    records = []
    for index,((component,sub),old) in enumerate(zip(fields,slots)):
        word = raw[8*index:8*(index+1)]
        require(int(old['slot'])==index and old['component']==component and word.hex()==old['signed_source_hex'],
                'archived slot '+str(index))
        require(struct.pack('<d', float(old['value'])) == word, 'historic numeric/byte correspondence')
        records.append(dict(slot=index,byte_offset=8*index,component=component,component_index=sub,
                     encoding='IEEE754 little-endian binary64',archived_value_hex=word.hex(),
                     archived_value=float(old['value']),new_value=None,new_value_hex=None,new_status=PENDING))
    values=struct.unpack('<108d',raw)
    require(values[0]==0 and list(values[1:9])==eq['q8'] and list(values[9:17])==eq['qvel'] and
            list(values[17:25])==eq['warmstart'] and list(values[25:33])==reference==eq['reference_q8'] and
            all(v==0 for v in values[33:107]) and values[107]==1,'archive baseline correspondence')
    require(tuple(reference[-2:])==(-0.02499,0.02499) and list(values[7:9])!=reference[-2:],
            'measured fingers distinct from commands')
    a.table('state_108/slot_layout.csv',records)
    a.report('state_108/receipt.json',dict(layout_status='PASS_STATIC_HISTORICAL_LAYOUT',expected_slots=108,
                 historical_input_sha256=sha(raw),historical_qpos_fingers_m=values[7:9],
                 historical_ctrl_fingers_m=reference[-2:],new_status=PENDING,new_main_data_created=False,
                 new_observed_slots=0,new_main_state_sha256=None,new_finger_qpos_m=None,new_warmstart=None,
                 rebind='Regenerate equilibrium from compiled dynamics; check 8191 flags and per-component extents, time=0, row-0 references, native restore/get exact bytes including warmstart.'))


def local(a, pairs):
    history=a.data(C+'C/geometry_binding/geometry_proof.json')
    rows=a.rows(C+'C/geometry_binding/pair_interval_separators.csv')
    domain=a.data(C+'C/geometry_binding/local_safe_domain.json')
    require([(r['geom_i'],r['geom_j']) for r in rows]==pairs,'local separators/order')
    dims=[]
    for i,(axis,unit,c,lo,hi) in enumerate(zip(domain['axes'],domain['units'],domain['center'],domain['lower'],domain['upper'])):
        require(lo <= c <= hi and domain['mechanical_min'][i]<=lo<=hi<=domain['mechanical_max'][i], 'mechanical domain '+axis)
        dims.append(dict(axis=axis,unit=unit,archived_lower=lo,archived_center=c,archived_upper=hi,
                        archived_slider_independent=(i>=6),new_domain_lower=None,new_domain_upper=None))
    require(len(dims)==8 and domain['independent_slider_offsets'], '8D geometry')
    a.table('local_geometry/axis_domain.csv',dims)
    examined=[]
    for r in rows:
        normal=json.loads(r['normal_json'])
        require(sum(Fraction(v)**2 for v in normal)<=1, 'nonexpansive support normal')
        # Reconstruct from the serialized downward separation and upward motion allowance.
        lower=Fraction(float(r['anchor_separation_lower_m']))-Fraction(float(r['pair_displacement_upper_m']))
        require(lower>0 and r['status']=='CERTIFIED', 'historical separator arithmetic')
        conservative=float(lower)
        if Fraction.from_float(conservative)>lower:
            bits,=struct.unpack('<Q',struct.pack('<d',conservative))
            conservative,=struct.unpack('<d',struct.pack('<Q',bits-1))
        examined.append(dict(a=r['geom_i'],b=r['geom_j'],archived_rechecked_difference_lower_m=conservative,
                            archived_reported_m=float(r['continuous_distance_lower_m']),new_lower_m=None,status=PENDING))
    limiting=min(examined,key=lambda r:r['archived_reported_m'])
    require([limiting['a'],limiting['b']]==history['limiting_pair'] and
            limiting['archived_reported_m']==history['conservative_minimum_m'], 'past limiting pair')
    a.table('local_geometry/separator_register.csv',examined)
    a.report('local_geometry/receipt.json',dict(archived_separation_arithmetic_checked=85,dimensions=8,
            historical_reference_only_m=limiting['archived_reported_m'],historical_limiting_pair=history['limiting_pair'],
            new_certified_pairs=0,new_unresolved_cells=None,new_worst_lower_m=None,status=PENDING,
            required='Use new model compiled vertices/body transforms, equilibrium and displaced sliders, rebind path and stop reach tube; recompute interval FK, support separation, displacement and outward rounding over 8D.'))


def exact_spd(matrix):
    """Exact elimination on historical binary64 inputs. Checks every pivot."""
    m=[[Fraction.from_float(float(x)) for x in row] for row in matrix]
    n=len(m)
    require(all(len(row)==n for row in m) and m==[list(col) for col in zip(*m)], 'metric symmetry')
    pivots=[]
    for j in range(n):
        pivot=m[j][j];require(pivot>0, 'metric pivot');pivots.append(float(pivot))
        for i in range(j+1,n):
            for k in range(i,n):
                m[k][i]-=m[k][j]*m[i][j]/pivot
    return pivots


def terminal(a, freeze, slot_reference):
    sel=a.data(C+'E/terminal_candidates/selected_shape_definition.json')
    equality=a.data(C+'F/terminal_invariance/strip5_constraint_map.json')
    inc=a.data(C+'F/strip5_branch_bound/full_inclusion.json')
    cells=[r for r in a.rows(C+'F/strip5_branch_bound/strip5_cells.csv') if r['radius_den']=='32']
    by_id={r['id']:r for r in cells};children=collections.defaultdict(list)
    for row in cells:
        children[row['parent']].append(row)
    full=(Fraction(-1),Fraction(1))
    def box(row):
        result=[full]*24;result[0]=(Fraction(row['u0_lo']),Fraction(row['u0_hi']))
        second=int(row['secondary_generator'])
        if second>=0:
            require(0<second<24,'secondary generator')
            result[second]=(Fraction(row['u2_lo']),Fraction(row['u2_hi']))
        else:
            require((Fraction(row['u2_lo']),Fraction(row['u2_hi']))==full,'unsplit second generator')
        require(all(l<h for l,h in result), 'ordered generator ranges')
        return result
    root,=children['']
    require(box(root)==[full]*24 and len(cells)==len(by_id), 'root scope')
    seen=set(); leaves=[]
    def walk(r):
        require(r['id'] not in seen and r['strip']=='5' and int(r['reference_count'])==247,'node identity')
        seen.add(r['id']); base=box(r); kids=children[r['id']]
        if r['is_leaf']=='True':
            require(not kids,'leaf descendants')
            leaves.append(r)
            return
        require(len(kids)==2 and all(int(k['depth'])==int(r['depth'])+1 for k in kids),'binary split')
        b,c=map(box,kids)
        diffs=[i for i in range(24) if (base[i]!=b[i] or base[i]!=c[i])]
        require(len(diffs)==1,'one dimension split')
        x=diffs[0]; l,h=sorted([b[x],c[x]])
        require(l[0]==base[x][0] and h[1]==base[x][1] and l[1]==h[0], 'exact parent tiling')
        for k in kids: walk(k)
    walk(root)
    require(len(seen)==len(cells)==63 and len(leaves)==32,'R32 tree coverage')
    volume=sum(math.prod((h-l)/2 for l,h in box(r)) for r in leaves)
    require(volume==1,'exact leaf union volume')
    radius=Fraction(sel['radius_exact']);require(float(radius)==freeze['radius']==0.03125,'A_R/32')
    pivots=exact_spd(freeze['P'])
    require(len(pivots)==24 and len(freeze['center'])==len(freeze['scale_D'])==24 and
            all(v>0 for v in freeze['scale_D']), '24D metric and scale')
    encoded=struct.unpack('<108d',bytes.fromhex(freeze['initial_hex']))
    require(list(encoded[1:25])==freeze['center'],'past metric center vector')
    require((encoded[1]==slot_reference[0]),'row 0 yaw')
    a.table('terminal_invariance/coordinate_map.csv',[dict(metric_index=i,state_component=('qpos','qvel','qacc_warmstart')[i//8],
           axis=i%8,source_slot=1+i,archived_center=freeze['center'][i],archived_positive_scale=freeze['scale_D'][i],
           new_center=None,new_scale=None) for i in range(24)])
    selected=next(x for x in inc['radii'] if x['radius_den']==32)
    a.report('terminal_invariance/receipt.json',dict(metric_coordinates=24,archived_exact_positive_pivots=len(pivots),
             historical_direct_bound=selected['B_P_norm_upper'],radius=float(radius),historical_condition_list=inc['conditions'],
             archived_solver_equality=equality['soft_equality'],archived_solver_warm=equality['warmstart'],status=PENDING,
             new_P_norm_bound=None,new_unresolved=None,recompute=['new equilibrium/fiber/ctrl/warm', 'pinned CPU/libm and runtime FP state',
             'CRB and bias, finite Newton constraint, implicitfast and native rounding through final writeback',
             'leaf inclusion under pinned new numerical map']))
    report=[]
    for r in sorted(leaves,key=lambda x:x['id']):
        require(r['status_A']==r['status_B']=='PASS' and 0<float(r['direct_successor_P_norm_upper'])<float(radius),
                'historical leaf bound check')
        report.append(dict(id=r['id'],parent=r['parent'],depth=r['depth'],u0_lo=r['u0_lo'],u0_hi=r['u0_hi'],
               secondary=r['secondary_generator'],secondary_lo=r['u2_lo'],secondary_hi=r['u2_hi'],
               archived_direct_upper=float(r['direct_successor_P_norm_upper']),new_successor_upper=None,
               new_model_binding=PENDING))
    a.table('strip5_branch_bound/leaf_registry.csv',report)
    a.report('strip5_branch_bound/receipt.json',dict(tree='PASS_EXACT_RATIONAL_PARTITION',nodes=63,leaves=32,
            exact_volume_fraction=str(volume),max_archived_leaf_bound=max(r['archived_direct_upper'] for r in report),
            historical_global_direct_upper=selected['B_P_norm_upper'],new_numerically_proved_leaves=0,
            open_new_leaf_obligations=32,new_successor_upper=None,status=PENDING))


def branches(a, reference):
    ref=a.rows('bench_evidence/reference_247.csv')
    policy=a.data(C+'D/settling_criteria/policy.json')
    ref_cols=['q%d_rad'%n for n in range(1,7)]+['left_m','right_m']
    q=[tuple(float(r[k]) for k in ref_cols) for r in ref]
    dt_ns=int(policy['dt_ns'])
    require(len(q)==247 and len(set(q))>=2 and
            all(int(row['index'])==i and abs(float(row['time_s'])*1e9-i*dt_ns)<1e-5 for i,row in enumerate(ref)),
            'reference grid')
    require(list(q[0])==reference and all(r[1:]==q[0][1:] for r in q),'only J1 varies')
    base=C+'F/prefix_rebinding/'
    p_rows=a.rows(base+'247_prefix.csv');t_rows=a.rows(base+'493_timing.csv');i_rows=a.rows(base+'986_inflight.csv')
    binding=a.data(base+'final_binding.json')
    expected,brs,pfs=[],[],[]
    for p in range(len(q)):
        timing_rows=[p,p+1] if p+1<len(q) else [p]
        for last in timing_rows:
            b=len(brs)
            for offset in (0,1): expected.append((p,b,last,offset))
            brs.append(dict(branch=b,prefix=p,last_reference_row=last,committed_future_row=(last!=p),
                    ref_time_s=ref[last]['time_s'],subcases=2,new_settled=None,new_finite_end_s=None,status=PENDING))
        pfs.append(dict(prefix=p,reference_time_s=ref[p]['time_s'],timings=len(timing_rows),
                    subcases=2*len(timing_rows),new_latest_entry_s=None,new_drift_by_axis=None,status=PENDING))
    keys=('prefix','branch','last_reference_row','offset')
    require([tuple(int(r[k]) for k in keys) for r in i_rows]==expected and len(set(expected))==986,
            'inflight tuple parity')
    require([(r['prefix'],r['subcases']) for r in pfs]==[(int(r['id']),int(r['subcases'])) for r in p_rows],
            'prefix parity')
    require([(r['branch'],r['subcases']) for r in brs]==[(int(r['id']),int(r['subcases'])) for r in t_rows],
            'timing parity')
    bind_path=a.read(C+'C/equilibrium_search/bench_path.npz')
    require(all(r['path_sha256']==sha(bind_path) and r['policy_sha256']==a.used[C+'D/settling_criteria/policy.json']['sha256']
                for r in itertools.chain(p_rows,t_rows,i_rows)), 'historic branch dependencies')
    a.table('prefix_247/prefixes.csv',pfs)
    a.table('timing_493/timings.csv',brs)
    a.table('inflight_986/inflight.csv',[dict(prefix=p,branch=b,last_reference_row=l,offset=o,new_entry_s=None,
            new_all_settled_s=None,new_dwell_s=None,new_hold_s=None,new_finite_end_s=None,
            new_drift_by_axis=None,new_geometry_lower_m=None,status=PENDING) for p,b,l,o in expected])
    original=binding['old_finite']; old_latest=max(float(r['final_entry_s']) for r in i_rows)
    old_end=max(float(r['finite_end_s']) for r in i_rows)
    require((old_latest,old_end)==(original['latest_entry_s'],original['latest_end_s']), 'archived timing maxima')
    dwell=policy['dwell_ns'];hold=policy['additional_hold_ns']
    require(dwell==hold==200000000 and not dwell%dt_ns and not hold%dt_ns,'physical duration policy')
    for folder,count in [('prefix_247',len(pfs)),('timing_493',len(brs)),('inflight_986',len(expected))]:
        a.report(folder+'/receipt.json',dict(static_key_enumeration='PASS',case_keys=count,reference_rows=len(q),
           distinct_reference_vectors=len(set(q)),reference_grid_ns=dt_ns,control_channels=8,
           source_derivation='prefix p permits last row p or p+1 if present; each timing has 0 or 1 in-flight step',
           dwell_steps=dwell//dt_ns,hold_steps=hold//dt_ns,archived_latest_entry_s=old_latest,
           archived_latest_finite_end_s=old_end,new_model_certified_cases=0,new_latest_entry_s=None,
           new_finite_end_s=None,new_drift=None,new_min_clearance=None,status=PENDING,
           required='Compute finite reachable edges/fibers, check speeds and two dwell windows per frozen policy; prove current stop-owner and binding.'))
    return len(pfs),len(brs),len(expected)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--snapshot',action='store_true',help='Copy just the verified 06J inputs into output')
    args=p.parse_args();a=Audit(args.source,args.out)
    freeze=a.data(C+'H/inputs/freeze.json')
    eq=a.data(C+'C/equilibrium/bound_candidate.json')
    required_pairs=geometry(a)
    state(a,freeze,freeze['reference'],eq)
    local(a,required_pairs)
    terminal(a,freeze,freeze['reference'])
    counts=branches(a,freeze['reference'])
    if args.snapshot:
        a.write('tests/math/input_snapshot/SHA256SUMS',(args.source/'SHA256SUMS').read_bytes())
        for path in sorted(a.used):
            a.write('tests/math/input_snapshot/'+path,a.read(path))
    a.report('tests/math/source_hashes.json',dict(parent_manifest_sha256=J_MANIFEST,files=list(a.used.values())))
    a.report('tests/math/receipt.json',dict(status='PASS_STATIC_STRUCTURE_ONLY',uncompiled_model_loaded=False,
           new_main_mjdata_created=False,step_calls=0,fcl_queries=0,geometry_pairs=136,check_pairs=85,
           histogram_rebuilt={'prefix':counts[0],'timing':counts[1],'inflight':counts[2]},
           new_model_certificate_status=PENDING,source_files=len(a.used)))
    print('static structure verified; offline reachability and runtime state remain open')


if __name__=='__main__':
    main()

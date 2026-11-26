"""Read separate sealed acceptance and evaluation records; keep original physical denominators."""
import sys,csv
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'audit'))
from sources import verified,j,ROOT,sha,V,save,write_rows
rows=[]
for key in ('online','indep','reappear'):
 a=verified(key,'results/acceptance.json');b=verified(key,'results/coobs/coobservation_summary.json')
 x=j(b);acc=j(a);q=x['per_method']['V1']['M3']['qualified_coobs']
 rows.append(dict(version=V[key],source_group=acc.get('physical_source_group_id') or acc.get('source_group_id') or acc.get('rollout_id') or 'see sealed acceptance',exposures=x['formal_exposures'],contact_exposures=x['contact_sampled_exposures'],
     qualified_contact_exposures=q['unique_contact_sampled_exposures'],paired_nonzero_tactile=q['unique_tactile_samples'],duration_s=q['longest_continuous_s'],
     physical_source_count=1,instance='same frozen carton proxy',method='V1/M3 qualified_coobs',acceptance_sha=sha(a),coobs_sha=sha(b)))
write_rows('thesis_summary/历史接触共观测.csv',rows)
p=verified('a','thesis_summary/父版本第一阶段实验台账.csv')
arch=list(csv.DictReader(p.open(encoding='utf-8-sig')))
event=next(x for x in arch if x['topic']=='完全出画和重新入画')
d=j(verified('02','results/decision.json'));h=j(verified('05','raw_index/history_summary.json'));f=j(verified('04a','results/decision.json'))
prep=j(verified('prep','geometry/range_receipt.json'));local=j(ROOT/'local_geometry_binding/binding.json')
save('thesis_summary/context.json',dict(reappearance=event,source_sha256=sha(p),robust02_B=d['methods']['B']['whole_box_lower_m'],
    robust02_number_of_historical_sources=d['source_physical_groups'],robust04a_static=f['zero_motion_result'],robust04a_motion=f['dynamic_motion_admission'],
    robust05_history={'records':h['records'],'lineages':h['source_lineages'],'integrated_rows':h['archived_integrated_rows']},
    prep_source='SIM-VT-ROBUST-06-PREP geometry/range_receipt.json',prep_hash=sha(verified('prep','geometry/range_receipt.json')),
    robust06a_continuous_lower_m=local['lower_m'],new_study_physical_sources=0))
print([(x['qualified_contact_exposures'],x['paired_nonzero_tactile'],x['duration_s']) for x in rows])

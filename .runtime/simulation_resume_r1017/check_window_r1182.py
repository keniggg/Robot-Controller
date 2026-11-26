import json,sys
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'transient_depth_checks_r1182';s,b=_storage(out,'ssd');out.mkdir();manifest=C/'source_manifest_r1170.json'
child=r'''
import json,hashlib,os
from pathlib import Path
import numpy as np
from simulation_validation.unknown_packet import load_packet
from simulation_validation.sensor_fault import derive_depth,validate
from simulation_validation.evidence import reference,write_new
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');p=C/'link_r1175/experiments/gpu_render_task_r1177/physics'
a=json.loads((C/'transient_depth_plan_r912/fault.json').read_bytes());b=json.loads((C/'transient_depth_speed_plan_r1181/fault.json').read_bytes());validate(b)
assert {k for k in a if a[k]!=b[k]}=={'active_until_frame'} and b['active_until_frame']==450
rows=[]
for i in [0,299,300,449,450,759,849]:
 original=p/'public_sensor_stream'/('frame_%06d'%i);derived=p/'derived_sensor_stream'/('frame_%06d'%i)
 meta,arrays=load_packet(original);dmeta,darrays=load_packet(derived);depth=arrays['depth_raw'];before=depth.tobytes()
 old,oldreceipt=derive_depth(depth,meta['camera']['depth_scale'],a,i);new,newreceipt=derive_depth(depth,meta['camera']['depth_scale'],b,i)
 assert old.tobytes()==darrays['depth_raw'].tobytes()
 assert meta['stamp_ns']==dmeta['stamp_ns'] and meta['run_id']==dmeta['run_id']
 assert np.array_equal(arrays['color_bgr'],darrays['color_bgr'])
 assert depth.tobytes()==before
 assert not np.any(new[depth==0])
 if i<450:assert new.tobytes()==old.tobytes() and newreceipt['stress_active']
 else:assert new.tobytes()==before and newreceipt['changed_pixels']==0 and not newreceipt['stress_active']
 rows.append(dict(frame_index=i,original=reference(original/'sensor.json'),actual_derived=reference(derived/'sensor.json'),old_matches_recorded=True,original_immutable=True,source_stamp_ns=meta['stamp_ns'],source_simulation_time_sec=meta['simulation_time_sec'],new_receipt=newreceipt,original_existing_holes_preserved=True))
write_new(Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'results.json',dict(all_passed=True,case_count=len(rows),cases=rows,only_changed_factor='active_until_frame900to450',physical_steps=0,algorithm_qualification_claim=False,full_task_success=False))
'''
write_new(out/'criteria.json',dict(plan=reference(C/'transient_depth_speed_plan_r1181/criteria.json'),source_manifest=reference(manifest),frames=[0,299,300,449,450,759,849],physical_steps=0,storage_binding=b))
iso=run_isolated(out/'boundary',manifest,['-c',child],cpus=[8,9],timeout_sec=60)
p=out/'boundary/results.json';r=json.loads(p.read_bytes()) if p.exists() else {}
result=dict(all_passed=bool(iso['passed'] and r.get('all_passed')),isolation=iso,boundary=reference(p) if p.exists() else None,source_unchanged=True,physical_steps=0)
write_new(out/'results.json',result);s.validate(out,expected=b);print(json.dumps(result));raise SystemExit(0 if result['all_passed'] else 2)

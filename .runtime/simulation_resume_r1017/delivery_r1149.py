import sys,json,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import write_new,reference
from simulation_validation.isolation import _storage
from simulation_validation.gpu_session_service import launch,ROOT,unit_info,BROKER,DISPATCH
from simulation_validation.render_kit_delivery import artifacts
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'render_kit_start_r1149';s,b=_storage(o,'ssd');o.mkdir();kit=C/'windows_render_package_r1148/kit';_,_,meta=artifacts(kit)
units={u:unit_info(u) for u in ['simulation-gpu-render-task-r1116.service','simulation-render-data-r1130.service',BROKER,DISPATCH,'simulation-render-kit-r1149.service']}
assert all(v.get('ActiveState') not in ('active','activating','deactivating') for v in units.values()),units
command=['/usr/bin/python3','-B','-m','simulation_validation.render_kit_delivery','run','--bundle',str(kit),'--output',str(C/'render_kit_delivery_r1149'),'--access',str(ROOT/'access/access.json'),'--lifetime-sec','1800']
result=launch('simulation-render-kit-r1149.service',command,1830.);write_new(o/'start.json',result)
ready=C/'render_kit_delivery_r1149/ready.json';end=time.monotonic()+10
while not ready.exists() and time.monotonic()<end:time.sleep(.1)
assert ready.exists(),'kit service not ready'
write_new(o/'receipt.json',dict(start=reference(o/'start.json'),ready=reference(ready),kit=reference(kit/'render-kit.json'),bundle_sha256=meta['bundle_sha256'],source_checks=reference(C/'render_functional_checks_r1147/results.json'),scope='GET-only authenticated review kit; session503; no physics/task/inference activation',storage_binding=b))
(o/'helper.py').write_bytes(Path(__file__).read_bytes());s.validate(o,expected=b);r=json.loads(ready.read_bytes());print(json.dumps(dict(ready=True,bundle_sha256=meta['bundle_sha256'],expires_epoch_sec=r['started_utc_ns']/1e9+1800,url='https://192.168.26.129:8770/render-kit.json'),ensure_ascii=False))

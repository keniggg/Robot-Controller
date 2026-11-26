import hashlib,json,time,xmlrpc.client
from pathlib import Path
import yaml
s=Path(Path('/tmp/current_full_nodes_resume_stage').read_text());out=Path(json.loads((s/'output.json').read_text())['output']);w=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
class T(xmlrpc.client.Transport):
 def make_connection(self,host):
  c=super().make_connection(host);c.timeout=3;return c
m=xmlrpc.client.ServerProxy('http://localhost:11311',transport=T());caller='/startup_configuration_readback'
def get(n):
 r=m.getParam(caller,n)
 if r[0]!=1:raise RuntimeError(n+': '+r[1])
 return r[2]
model=get('/robot_description');modelsha=hashlib.sha256(model.encode()).hexdigest()
plan=json.loads((s/'plan.json').read_text())
handeye=get('/handeye');expected=yaml.safe_load((Path('/home/zhuyupei/alicia_wa_full/.runtime/nov24_observe_return_replay.MSbCr67I/manual30_pair_candidate/handeye_config.yaml')).read_text())['handeye']
keys=['/grasp/unknown_observe_return_max_observations','/grasp/unknown_observe_return_session_version','/gui/joint_direct_mode','/grasp_6d/remote/server_url','/mujoco_digital_twin/server_url']
values={k:get(k) for k in keys}
report=dict(timestamp_ns=time.time_ns(),model_sha256=modelsha,model_matches=modelsha==plan['model_sha256'],handeye_matches=handeye==expected,handeye=handeye,parameters=values,production_fix_deployed=False,grasp_started=False)
(out/'selected_configuration_readback.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps({k:v for k,v in report.items() if k!='handeye'}))

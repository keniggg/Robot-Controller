from pathlib import Path
import ast,hashlib,json,xml.etree.ElementTree as E
W=Path.cwd(); V=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_frozen_no_skin_20261012T021050Z/verification'); S=V.parent
stage=W/'.runtime/gen8_fk_context_precompute_20261012'; manifest=stage/'delivery_manifest.json'
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
read=lambda p:json.loads(Path(p).read_text())
def xml_summary(p):
 root=E.parse(p).getroot();return {k:sum(int(s.get(k,0)) for s in root.iter('testsuite')) for k in ['tests','failures','errors','skipped']}
expected={'observation_endpoint_precompute.py':'8510163f25b6c2ec7e9344f9010e43c94df82b1fac7ec936e4a84080c2159bcd','reachable_observation_views.py':'b1fc30c122866bad3fecfdb7c5c8c41d9377fb28e68d5eab9d4621a92e9d3ebb'}
for name,digest in expected.items():assert sha(stage/'src/alicia_grasp_modes/src/alicia_grasp_modes'/name)==digest
final_xml=V/'gen8_fk_precompute_independent_final.xml'; final_log=V/'gen8_fk_precompute_independent_final.log'; summary=xml_summary(final_xml)
assert summary==dict(tests=217,failures=0,errors=0,skipped=0),summary
imports=json.loads(final_log.read_text().splitlines()[0])
for name,row in imports.items():assert row['sha256']==expected[Path(row['path']).name] and sha(row['path'])==row['sha256']
# Undo only the reviewed three additions/replacement and compare the whole generator AST.
rel='src/alicia_grasp_modes/src/alicia_grasp_modes/reachable_observation_views.py'
a=ast.parse((W/rel).read_text());b=ast.parse((stage/rel).read_text())
b.body=[n for n in b.body if not(isinstance(n,ast.ImportFrom) and n.module=='observation_endpoint_precompute')]
class Undo(ast.NodeTransformer):
 def generic_visit(self,node):
  for field,value in ast.iter_fields(node):
   if isinstance(value,list):
    for i,n in list(enumerate(value)):
     if isinstance(n,ast.Assign) and isinstance(n.value,ast.Call) and isinstance(n.value.func,ast.Name) and n.value.func.id=='PreparedEndpointSupportBound':
      assert isinstance(value[i-1],ast.Expr) and value[i-1].value.func.id=='remaining'
      assert isinstance(value[i+1],ast.Expr) and value[i+1].value.func.id=='remaining'
      value[i-1:i+2]=[];break
  return super().generic_visit(node)
 def visit_Call(self,node):
  if isinstance(node.func,ast.Name) and node.func.id=='prepared_support_bound':return ast.parse('observation_endpoint_support_bound(fk, q, errors, normal, offset, gripper, opening_width_m)',mode='eval').body
  return self.generic_visit(node)
assert ast.dump(a,include_attributes=False)==ast.dump(Undo().visit(b),include_attributes=False)
scope=['src/alicia_grasp_modes/tests/'+s for s in ['test_gen8_endpoint_precompute_independent.py','test_gen8_precompute_gen20_equivalence.py','test_reachable_observation_views.py','test_reachable_observation_early_qualified.py','test_reachable_observation_exposure_tiers.py','test_reachable_observation_optical_side.py','test_reachable_observation_integration.py','test_observation_fk_first_strict.py']]+['src/alicia_flexible_grasp_supervisor/tests/'+s for s in ['test_observation_following_support.py','test_observation_tracking_contract.py']]
d=read(manifest);assert d['passed'] is True
for row in d['files']:
 p=stage/row['path'];assert sha(p)==row.get('candidate_sha256',row.get('sha256'))
 assert (sha(W/row['path']) if (W/row['path']).exists() else None)==row['base_sha256']
known={}
for variant in ['baseline','candidate']:
 p=V/('gen8_fk_precompute_gen20_'+variant+'.xml');counts=xml_summary(p)
 assert counts==dict(tests=7,failures=2,errors=0,skipped=0)
 known[variant]=dict(xml=str(p),sha256=sha(p),summary=counts)
equality=V/'gen8_fk_precompute_gen20_exact_equivalence.json';assert read(equality)['passed']
related=[final_xml,final_log,equality,S/'gen8_analysis/fk_context_precompute/result.json',S/'gen8_analysis/fk_context_precompute/analysis_receipt.json']
report=dict(schema=1,passed=True,delivery_manifest=str(manifest),delivery_sha256=sha(manifest),scope='Request-local endpoint support precomputation; immutable model/CAD/plane/error terms only.',candidate_files=d['files'],test_scope=scope,summary=summary,actual_imports=imports,evidence_sha256={str(p):sha(p) for p in related},independent_cases=66,existing_cases=151,command='PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ROS_MASTER_URI=http://127.0.0.1:9 /usr/bin/python3 .runtime/gen8_fk_precompute_independent_20261012/run_stage.py -q -p no:cacheprovider [new 2 tests + original 8 scope paths] --junitxml='+str(final_xml),checks=['432 configurations across openings/errors/normals and extreme/random actual URDF q compare all receipt fields exactly, including float.hex.', '3 mm support threshold +/- 1e-12, invalid physical contracts, finite shape and URDF-limit checks match original.', 'Caller arrays/model/CAD mutation cannot alter prepared snapshot; subsequent request recomputes and matches updated original.', 'Final original endpoint rejection blocks proposals even when prepared receipt passes; source/CAD/workingvolume/arrival gates preserved.', 'Preparation consumes original 2-second budget and expiration blocks solver; fresh per-generator instance, no cross-request reuse.', 'Two controlled-clock GEN20 objectives compare all generated candidates and audit fields against SHA-pinned before-source fixture.', 'After reversing only prepared import/declaration and constraint-call substitution, entire generator AST equals original; original physical_corners and final complete_endpoint unchanged.'],unchanged_shared_guard_sha256=sha(W/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/observation_path_guard.py'),baseline_known_failures=dict(runs=known,explanation='Old GEN20 wall-dependent assertions fail identically before/after: selected joint-only edge 40.03397213519898 versus expected 40 +/- .01; a third qualified proposal does not support applying one historical relative arrival error as a guarantee to all proposals. Controlled-clock full results are identical. These two legacy assertions were not modified or counted as passing.',initial_parallel_wall_fixture_error='Initial mixed run additionally exceeded non-real-time wall assertion 2.01 seconds at 2.066 seconds while another offline suite ran. Sequential before/after runs have no fixture error; original algorithm budget and final post-check remain unchanged.'),limitations=['Tests and timings are offline; no guarantee of hard realtime under camera/ROS load.','Candidate endpoints still require original current-source, strict complete path, scene collision and measured arrival gates; this review authorizes no physical motion.','Full integrated actual-tree regression is parent responsibility after installation.','Initial attempt had two incorrect test paths and zero collected tests; retained original log/XML.'],motion_commands_sent=False,robot_nodes_restarted=False,temperature_queried=False)
report['command'] = ['/usr/bin/python3', '.runtime/gen8_fk_precompute_independent_20261012/run_stage.py', '-q', '-p', 'no:cacheprovider', '.runtime/gen8_fk_precompute_independent_20261012/test_gen8_endpoint_precompute_independent.py', '.runtime/gen8_fk_precompute_independent_20261012/test_gen8_precompute_gen20_equivalence.py', *scope[2:], '--junitxml='+str(final_xml)]
report['environment'] = dict(PYTHONNOUSERSITE='1', PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', ROS_MASTER_URI='http://127.0.0.1:9', setup=['/opt/ros/noetic/setup.bash', str(W/'devel/setup.bash')], PYTHONPATH_prefix=[str(W/p) for p in ['src/alicia_grasp_modes/src', 'src/alicia_flexible_grasp_supervisor/src', 'src/alicia_grasp_modes/tests', 'src/alicia_flexible_grasp_supervisor/tests']])
report['test_bootstrap'] = dict(path=str(W/'.runtime/gen8_fk_precompute_independent_20261012/run_stage.py'), sha256=sha(W/'.runtime/gen8_fk_precompute_independent_20261012/run_stage.py'), mechanism='Prepend partial candidate package path before canonical imports; final actual-tree tests use ordinary imports without this bootstrap.')
out=V/'gen8_fk_precompute_independent_review.json'
with out.open('x') as f:json.dump(report,f,ensure_ascii=False,indent=2);f.write('\n')
print(json.dumps(dict(passed=True,path=str(out),sha256=sha(out),delivery_sha256=sha(manifest),summary=summary)))

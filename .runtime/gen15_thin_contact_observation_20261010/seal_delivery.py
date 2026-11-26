from pathlib import Path
import os,json,hashlib,tarfile,difflib,math,xml.etree.ElementTree as ET
w=Path.cwd();b=w/'.runtime/gen15_thin_contact_observation_20261010'
new=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_restart_20261010T002347Z')
out=new/'verification/gen15_thin_contact_view_gap';assert os.path.ismount('/media/zhuyupei/SanStand')
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
fpath=w/'src/alicia_grasp_modes/tests/fixtures/gen15_thin_common_height_summary.json';f=json.loads(fpath.read_text())
manifest=json.loads((b/'source_before_manifest.json').read_text());prods=[p for p in manifest if '/tests/' not in p]
tests=[p for p in manifest if '/tests/' in p]+['src/alicia_grasp_modes/tests/test_thin_common_height_observation.py']
tests+=['src/alicia_grasp_modes/tests/fixtures/gen15_thin_common_height_summary.json']
prodhash={p:sha(w/p) for p in prods}
source=json.loads((out/'combined_r1_manifest.json').read_text())
assert source['source_unchanged'] and all(prodhash[p]==source['source_sha256'][p] for p in prods)
r2=json.loads((out/'backend_environment_r2_manifest.json').read_text());assert r2['exit_code']==0 and r2['source_unchanged']
r2['environment']['scipy_path']='/usr/lib/python3/dist-packages/scipy/__init__.py'
(out/'backend_environment_r2_manifest.json').write_text(json.dumps(r2,indent=2)+'\n')
# Keep the original environmental setup failure, superseding only the same nodeid.
latest={}
for name in ('combined_r1.xml','backend_environment_r2.xml'):
 for case in ET.parse(out/name).getroot().iter('testcase'):
  key=(case.get('classname').split('.')[-1],case.get('name'))
  latest[key]='failed' if case.find('failure') is not None or case.find('error') is not None else 'passed'
assert len(latest)==351 and set(latest.values())=={'passed'}
L,W=f['geometry']['obb_size_xyz_m'][:2];minor=68.01385047876752
intervals={}
for gap in (.05,.04975):
 lo,hi=0.,math.pi/4
 for _ in range(60):
  mid=(lo+hi)/2
  if L*math.sin(mid)+W*math.cos(mid)+.001<=gap:lo=mid
  else:hi=mid
 d=math.degrees(lo);intervals[str(gap)]=[minor-d,minor+d]
report=dict(version=1,source_audit_sha256=f['provenance']['source_audit_sha256'],
 production_source_sha256=prodhash, recorded_summary_fixture_sha256=sha(fpath),
 first_causal_sequence=[
  dict(event='first supplement qualified',frame_count=3,source_stamps_ns=[1791615346089222431,1791615346359218358,1791615346622430562]),
  dict(event='request17 completed zero-qualified contact search',local_entered=9,local_passed=0,local_rejected=9,moveit_checked=0),
  dict(event='terminal preview',stamp_ns=1791615350085121870,code='NEAR_FIELD_SURFACE_VIEW_REQUIRED'),
  dict(event='task failed',stamp_ns=1791615350177288532),
  dict(event='later detector loss after terminal',watch_receipt_ns=1791615350188071012,code='station_compute_retirement_context_changed')],
 gate_findings=dict(session_view_index=1,max_observations=3,deadline_ns=1791615911898043394,
  original_six_missing_side_angles_deg=[55,60,65,75,80,85],
  original_six_required_full_obb_width_mm=[62.251714,56.972274,51.266850,55.832981,61.203370,66.115574],
  old_bounded_missing_side_opportunities=0,
  recorded_common_height_mm=[1000*(r['contact_height_bounds_m'][1]-r['contact_height_bounds_m'][0]) for r in f['recorded_tabletop']['contact_boundary_profiles']],
  original_angle_samples_include_exact_minor=True,minor_angle_deg=minor,allowed_planar_angle_intervals_by_opening_m=intervals,
  whole_obb_width_with_1mm_clearance_at_exact_minor_m=W+.001,
  interpretation='The observation consumer discarded positive but thin bands, while its only accepted evidence kind was zero or absent-side rows; all six recorded absent-side directions exceeded the whole-OBB aperture. The exact minor axis was already generated.'),
 repair=dict(include_thin_default=False,only_after_completed_failed_contact_search=True,
  added_profile_fields=['angle_deg','negative_reach_m','positive_reach_m','maximum_side_reach_m'],
  added_gap_reason='insufficient_measured_common_height',fresh_current_surface_remeasurement_required=True,
  contact_or_motion_authorized=False,unchanged=['contact overlap requirement','tilted remeasurement','CAD/collision','whole OBB aperture','identity/source/registration','information gain','max observations/deadline','strict full-path gates']),
 tests=dict(unique_passed=351,failed_final=0,original_combined_passed=350,original_combined_environment_errors=1,
  superseding_same_nodeid_passed=1,new_targeted=32,not_additive=True,
  environment_error="User-site NumPy1.24.4 with system SciPy1.3.3: numpy.typeDict absent; no production workaround. Same old node passed in PYTHONNOUSERSITE=1 system NumPy1.17.4/SciPy1.3.3.",
  suites={n:sha(out/n) for n in ('targeted_r1.xml','combined_r1.xml','combined_r1_manifest.json','backend_environment_r2.xml','backend_environment_r2_manifest.json')}),
 limitations=[f['provenance']['limitations'],
  'The second-view transaction regression uses the recorded request17 zero-qualified counts and geometry with explicitly synthetic current two-side points and existing valid session/registration/gain fixtures. It proves software handoff, not an actual planned or executed second GEN15 view.',
  'Support-normal thin height does not prove a contact is impossible: GEN14 succeeded at tilted remeasurement. Initial preflight remains unchanged and all completed contact search and tilt gates still run.',
  'The recorded whole-OBB widths disqualify the old six observation directions independently. This does not assert every earlier session/gain guard in the historical call was reconstructed.',
  'No runtime reloaded, no robot action or hardware success during this subtask.'])
reportpath=new/'gen15_analysis/thin_common_height_observation_verification.json';reportpath.write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
diff=[]
with tarfile.open(b/'source_before.tar') as tar:
 for p in manifest:
  old=tar.extractfile(p).read().decode();now=(w/p).read_text()
  diff.extend(difflib.unified_diff(old.splitlines(True),now.splitlines(True),fromfile='before/'+p,tofile='after/'+p))
for p in tests:
 if p not in manifest:diff.extend(difflib.unified_diff([], (w/p).read_text().splitlines(True),fromfile='/dev/null',tofile='after/'+p))
(out/'changes.diff').write_text(''.join(diff))
delivery=dict(version=1,delivery_ready=True,all_delivery_files_frozen=True,
 files=[dict(path=p,sha256=prodhash[p]) for p in prods],test_files=[dict(path=p,sha256=sha(w/p)) for p in tests],
 source_backup=str(b/'source_before.tar'),source_backup_sha256=sha(b/'source_before.tar'),
 verification_directory=str(out),deployed=False,hardware_actions_performed=False,
 scope='Observation-only treatment of measured positive-but-thin support-normal common heights after completed zero-qualified contact search; all prior contact and execution gates retained.',
 tests=report['tests'],report=dict(path=str(reportpath),sha256=sha(reportpath)),changes=dict(path=str(out/'changes.diff'),sha256=sha(out/'changes.diff')))
(b/'delivery.json').write_text(json.dumps(delivery,indent=2,ensure_ascii=False)+'\n')
print(json.dumps({'delivery':str(b/'delivery.json'),'delivery_sha256':sha(b/'delivery.json'),'report':str(reportpath),'report_sha256':sha(reportpath),'unique_passed':len(latest)},indent=2,ensure_ascii=False))

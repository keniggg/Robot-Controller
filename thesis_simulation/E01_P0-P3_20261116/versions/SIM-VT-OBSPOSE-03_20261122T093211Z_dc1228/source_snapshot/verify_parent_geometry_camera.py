"""Verify the selected archived geometry, camera calibration, and physical deployment source by bytes."""
from pathlib import Path
import json
from make_windows_handoff import file_digest
ROOT=Path(__file__).resolve().parents[1]
PARENT=ROOT.parent/'SIM-VT-OBSPOSE-02_20261122T090810Z_26f7d7'
def read(p):return json.loads(p.read_text())
def main():
    hist={}
    for line in (PARENT/'SHA256SUMS').read_text().splitlines():
        sha,name=line.split('  ',1);hist[name]=sha
    names=['audit/camera_reuse.json','geometry/new_A_frozen.json','geometry/B_candidate_details.json','reports/A-B新构型冻结协议.md','geometry/finalist_native_binding.csv','results/schemes.csv']
    for name in names:assert file_digest(PARENT/name)[1]==hist[name]
    old=read(PARENT/names[0]);new=read(ROOT/'audit/detector_camera_identity.json')
    for pair in old['identical_controller_assets']:
        for k in ('controller','archive'):assert file_digest(Path(pair[k]))==(pair['bytes'],pair['sha256'])
        assert new['weights_sha256' if pair['role']=='weight' else 'wrapper_sha256']==pair['sha256']
    mount=old['measured_mount']
    for k in ('calibration','paired_urdf'):
        assert file_digest(Path(mount[k]['path']))[1]==mount[k]['sha256']
    node=old['hardware_software_selection']
    assert file_digest(Path(node['ros_perception_node']))[1]==node['ros_node_sha256']==new['sources_sha256'][new['relay_target']]
    assert read(PARENT/names[1])['candidate_id']=='A-J10-J30-ROOT5'
    assert 'B-OP-compromise-925-0' in read(PARENT/names[2])
    record=dict(verified_parent_sources={str(PARENT/n):hist[n] for n in names},parent_manifest_sha256=file_digest(PARENT/'SHA256SUMS')[1],
                camera_and_checkpoint_files=old['identical_controller_assets'],measured_mount=mount,
                live_ROS_query=False,sensor_input='MuJoCo frozen measured mount; ideal synthetic RGB-D',research_pipeline='M0/M3/Q1/Q2',matched_deployment_profile='carton_segment')
    (ROOT/'audit/parent_geometry_camera.json').write_text(json.dumps(record,indent=2,ensure_ascii=False)+'\n')
if __name__=='__main__':main()

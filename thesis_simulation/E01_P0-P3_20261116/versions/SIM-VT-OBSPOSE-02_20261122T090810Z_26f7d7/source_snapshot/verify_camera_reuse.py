"""Match archived carton segmentation assets to the real controller worktree by bytes."""
from pathlib import Path
from archive_recovery import D,P,R,read,save,sha

WORK = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
package = WORK/'src/alicia_flexible_grasp_supervisor'
frozen=read(P/'configs/detector_frozen.json')['environment']
rows=[]
for field,new in [('weight',WORK/'carton_segment_model/best.pt'),
        ('wrapper',package/'src/alicia_flexible_grasp/vision/yolov8_detector.py')]:
    archived=Path(frozen[field+'_path'])
    assert sha(new)==sha(archived)==frozen[field+'_sha256']
    rows.append(dict(role=field,controller=str(new),archive=str(archived),sha256=sha(new),bytes=new.stat().st_size))
profile=package/'src/alicia_flexible_grasp/vision/model_selection.py'
node=package/'scripts/perception_node.py'
assert "'carton_segment_model/best.pt'" in profile.read_text()
assert 'from alicia_flexible_grasp.vision.yolov8_detector import YOLOv8ObjectDetector' in node.read_text()
audit=read(D/'raw/independent_settled/measured_camera_audit.json')
for key in ('calibration','paired_urdf'):
    assert sha(Path(audit[key]['path']))==audit[key]['sha256']
save('audit/camera_reuse.json',dict(identical_controller_assets=rows,
    hardware_software_selection={'profile_source':str(profile),'profile_sha256':sha(profile),'profile':'carton_segment',
    'ros_perception_node':str(node),'ros_node_sha256':sha(node)},
    measured_mount={k:audit[k] for k in ('calibration','paired_urdf','mounting_source','limitations')},
    this_task='continuous geometric projection of the known simulation carton; zero camera acquisition, rendering, YOLO invocation or ROS runtime query',
    inference_in_prior_diagnostic=frozen['parameters'], deployment_profile_currently_selected='not checked on live apparatus',
    unknown_grasp_perception_equivalence='not established by matching the carton segment profile',
    projection_source=str(R/'source_snapshot/native/reappear_geometry.py'),projection_sha256=sha(R/'source_snapshot/native/reappear_geometry.py')))

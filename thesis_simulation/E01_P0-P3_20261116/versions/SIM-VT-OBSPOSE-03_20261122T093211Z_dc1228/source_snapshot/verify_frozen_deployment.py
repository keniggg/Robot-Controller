"""Identify the actual frozen checkpoint, deployment catkin relay and camera/detector profiles without starting ROS."""
import argparse, ast, hashlib, importlib.util, json, sys, xml.etree.ElementTree as ET
from pathlib import Path
import yaml
def h(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def j(p):
    return json.loads(p.read_bytes())
def main(root,parent,previous):
    work=Path("/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade")
    pkg=work/"src/alicia_flexible_grasp_supervisor"
    vis=pkg/"src/alicia_flexible_grasp/vision"
    cfg=j(parent/"configs/observation_vision.json")
    cpath=pkg/"config/camera.yaml";profile=yaml.safe_load(cpath.read_bytes())["perception"]
    spec=importlib.util.spec_from_file_location("obspose03_model_resolver",str(vis/"model_selection.py"))
    resolver=importlib.util.module_from_spec(spec);spec.loader.exec_module(resolver)
    name=profile["yolo_model_choice"];selection=resolver.select_yolo_model(profile,name,profile["yolo_target_class"])
    weight=Path(resolver.resolve_yolo_model_path(selection["model_path"],str(pkg),str(work))).resolve()
    wrapper=vis/"yolov8_detector.py";production_node=pkg/"scripts/perception_node.py"
    relay=work/"devel/lib/alicia_flexible_grasp_supervisor/perception_node.py"
    installed_node=next(ast.literal_eval(o.value) for o in ast.parse(relay.read_text()).body if isinstance(o,ast.Assign) and isinstance(o.targets[0],ast.Name) and o.targets[0].id=="python_script")
    assert Path(installed_node).resolve()==production_node.resolve()
    launch=pkg/"launch/sensors.launch"
    entries={e.get("name"):e.attrib for e in ET.parse(str(launch)).getroot().iter("node")}
    assert entries["perception_node"]["type"]=="perception_node.py"
    assert 'YOLOv8ObjectDetector' in production_node.read_text()
    assert (name,str(selection["task"]),profile["yolo_conf"],profile["yolo_iou"],profile["yolo_imgsz"],profile["yolo_device"])==("carton_segment","segment",.50,.45,640,"cpu")
    ds=cfg["dependencies"]
    assert h(weight)==h(Path(ds["weights"]["path"]))==ds["weights"]["sha256"]
    assert h(wrapper)==h(Path(ds["detector_wrapper"]["path"]))==ds["detector_wrapper"]["sha256"]
    assert selection["target_class"]=="carton" and selection["require_instance_mask"]
    original_class=cfg["detector_provenance"]["class_map"]
    assert {str(k):v for k,v in original_class.items()}=={"0":"carton"}
    identity=[weight,wrapper,production_node,relay,launch,cpath,vis/"model_selection.py",work/"devel/lib/python3/dist-packages/alicia_flexible_grasp/__init__.py",
              pkg/"scripts/camera_node.py",work/"devel/lib/alicia_flexible_grasp_supervisor/camera_node.py",parent/"configs/observation_vision.json",
              parent/"configs/m3_online_dependencies.json",parent/"models/frozen_scene/model.xml",parent/"configs/appearances/D.json",previous/"audit/detector_p0_receipt.json"]
    refs={str(p):h(p) for p in identity}
    for k in ("weights","detector_wrapper","detector_code","numpy_init","opencv_init","torch_init","ultralytics_init","renderer"):
        src=Path(ds[k]["path"]);assert h(src)==ds[k]["sha256"];refs[str(src)]=ds[k]["sha256"]
    orig=j(previous/"configs/detector_frozen.json")["environment"]
    m=ET.parse(str(parent/"models/frozen_scene/model.xml"))
    cams=[{"parent_body":body.get("name"),**c.attrib} for body in m.iter("body") for c in body.findall("camera") if c.get("name")==cfg["camera_name"]]
    assert len(cams)==1
    out={"status":"PASS_BYTE_IDENTITY_AND_DEPLOYMENT_ENTRY","runtime_source":"read-only checked catkin devel relay + launch + static camera.yaml + resolved checkpoint",
         "checkpoint":str(weight),"checkpoint_bytes":weight.stat().st_size,"weights_sha256":h(weight),"wrapper_byte_identical_to_simulation":True,
         "wrapper_sha256":h(wrapper),"production_workspace":str(work),"selected_profile":selection,"class_map":original_class,
         "original_runtime":{k:orig[k] for k in ("torch_version","opencv_version","ultralytics_version","parameters","model_task")},
         "launch_node":entries["perception_node"],"relay_target":installed_node,"launch_perception_hz":profile["detect_hz"],
         "physical_device_connections":0,"ROS_process_or_live_model_query":False,"current_hardware_loaded_weights":"unverified",
         "frozen_sim_camera":cams,"raster_wh":cfg["resolution_wh"],"note":"Original measured installation reproduced in frozen simulated sensor. Runtime evidence of a physical camera or robot was not collected.",
         "sources_sha256":refs}
    (root/"audit/detector_camera_identity.json").write_text(json.dumps(out,indent=2,ensure_ascii=False)+"\n")
    print(out["weights_sha256"],out["selected_profile"],out["frozen_sim_camera"])
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("root",type=Path);p.add_argument("parent",type=Path);p.add_argument("previous",type=Path)
    a=p.parse_args();main(a.root,a.parent,a.previous)

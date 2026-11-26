"""Check candidate import ordering without loading weights, rendering, or dynamics."""
import argparse
import json
import os
from pathlib import Path
import sys
import traceback


def module_info(name):
    module = sys.modules[name]
    return {'name':name, 'version':getattr(module,'__version__',None),
            'path':str(Path(module.__file__).resolve())}


def main(config):
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    status=dict(status='IMPORT_ORDER_BLOCKED',working_order='apply frozen visual imports before original worker',
                inference_calls=0,weight_load_count=0,new_mj_steps=0,render_calls=0,
                startup_numpy_loaded='numpy' in sys.modules)
    try:
        if status['startup_numpy_loaded']:
            raise RuntimeError('Expected a fresh process before loading original worker')
        from simulation_validation import observation_pilot_vision as vision
        lock=vision.prepare_vision_runtime(config)
        vision.use_local_caches(out)
        status['numpy_loaded_before_original_worker']='numpy' in sys.modules
        from simulation_validation import a_physics_worker, research_observation_pilot
        from simulation_validation.a_dynamic_model import load_engine
        from simulation_validation.cad_aperture import CadAperture
        from simulation_validation.evidence import reference, sha256_file, write_new
        from simulation_validation.research_carton_characterization import Capture, angle
        from simulation_validation.research_carton_settling import _audit_pair, _check_platform, _finite, _row
        from simulation_validation.research_fixed_fixture import validate_static_geometry
        from simulation_validation.trajectory_component import motion_contact_failure
        status['numpy_after_original_worker_import']=module_info('numpy')
        mj,np,engine=load_engine()
        status['original_engine_numpy_is_canonical']=np is sys.modules['numpy']
        status['engine_modules']=[module_info(n) for n in ('numpy','mujoco','mujoco_digital_twin_server')]
        import cv2
        import torch
        import ultralytics
        from ultralytics import YOLO
        import matplotlib.pyplot
        from mpl_toolkits.mplot3d import Axes3D
        status['actual_module_origins']=[module_info(n) for n in ('numpy','cv2','torch','ultralytics','matplotlib',
                                                                 'mpl_toolkits.mplot3d')]
        status['yolo_class']=YOLO.__module__+'.'+YOLO.__name__
        status['frozen_versions_match']=(torch.__version__==lock['detector_provenance']['torch_version']
                                        and ultralytics.__version__==lock['detector_provenance']['ultralytics_version']
                                        and cv2.__version__==lock['detector_provenance']['opencv_version']
                                        and mj.__version__==lock['mujoco_version'])
        status['numpy_matches_frozen_user_site']=str(Path(np.__file__).resolve()) == lock['dependencies']['numpy_init']['path']
        if not (status['original_engine_numpy_is_canonical'] and status['frozen_versions_match'] and
                status['numpy_matches_frozen_user_site']):
            raise RuntimeError('Module provenance does not match the frozen start diagnostic')
        status['status']='IMPORT_ORDER_PASS'
    except Exception as exc:
        status.update(error_type=type(exc).__name__, error=str(exc), traceback=traceback.format_exc())
    with (out/'worker_visual_import_order_check.json').open('x',encoding='utf-8') as f:
        json.dump(status,f,ensure_ascii=False,indent=2)
        f.write('\n')
    print(json.dumps(status,ensure_ascii=False),flush=True)
    if status['status']!='IMPORT_ORDER_PASS':
        raise SystemExit(1)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',type=Path,required=True)
    main(p.parse_args().config)

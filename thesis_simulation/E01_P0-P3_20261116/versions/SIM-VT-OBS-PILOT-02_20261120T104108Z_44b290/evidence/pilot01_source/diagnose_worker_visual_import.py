"""Isolated import-only reproduction of the combined worker dependency order."""
import argparse
import json
import os
from pathlib import Path
import sys
import traceback


MODULES = ('numpy','cv2','scipy','torch','ultralytics','matplotlib','matplotlib.axes',
           'matplotlib.pyplot','mpl_toolkits','mpl_toolkits.mplot3d','packaging',
           'PIL','mujoco','mujoco_digital_twin_server','sympy','grpc','google','sklearn')


def snapshot():
    result = {}
    for name in MODULES:
        if name not in sys.modules:
            continue
        m = sys.modules[name]
        result[name] = dict(file=getattr(m,'__file__',None), version=getattr(m,'__version__',None),
                            search_path=list(getattr(m,'__path__',[])))
    return result


def diagnose(args):
    report = {'status':'IMPORT_ONLY','new_mj_steps':0,'inference_calls':0,'renders':0,
              'when':{'python_bootstrap':snapshot()}, 'errors':[]}
    step='original worker module imports'
    try:
        # Replicate main startup imports and research run's initial lazy imports.
        from simulation_validation import a_physics_worker, research_observation_pilot
        from simulation_validation.a_dynamic_model import load_engine
        from simulation_validation.cad_aperture import CadAperture
        from simulation_validation.evidence import reference, sha256_file, write_new
        from simulation_validation.research_carton_characterization import Capture, angle
        from simulation_validation.research_carton_settling import _audit_pair, _check_platform, _finite, _row
        from simulation_validation.research_fixed_fixture import validate_static_geometry
        from simulation_validation.trajectory_component import motion_contact_failure
        from simulation_validation import observation_pilot_vision as vision
        report['when'][step]=snapshot()
        step='pinned visual imports setup'
        vision.prepare_vision_runtime(args.config)
        report['when'][step]=snapshot()
        step='original MuJoCo engine import'
        load_engine()
        report['when'][step]=snapshot()
        step='detector startup local caches and global imports'
        vision.prepare_vision_runtime(args.config)
        vision.use_local_caches(Path(os.environ['SIMULATION_VALIDATION_OUTPUT']))
        import cv2
        import numpy
        import torch
        import ultralytics
        report['when'][step]=snapshot()
        step='delegated YOLO class import wrapped by original message'
        from ultralytics import YOLO
        report['when'][step]=snapshot()
        report['status']='YOLO_CLASS_IMPORT_PASSED'
    except Exception as err:
        report.update(status='YOLO_CLASS_IMPORT_REPRODUCED',failure_step=step,
                      underlying_type=type(err).__name__,underlying_message=str(err))
        report['errors']=traceback.format_exception(type(err),err,err.__traceback__)
        report['when']['after_exception']=snapshot()
        print(''.join(report['errors']),flush=True)
    report['sys_path'] = sys.path
    report['config'] = str(args.config)
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'worker_visual_import_diagnostic.json'
    with output.open('x',encoding='utf-8') as f:
        json.dump(report,f,ensure_ascii=False,indent=2,default=str)
        f.write('\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ('when','errors','sys_path')},ensure_ascii=False),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',type=Path,required=True)
    diagnose(p.parse_args())

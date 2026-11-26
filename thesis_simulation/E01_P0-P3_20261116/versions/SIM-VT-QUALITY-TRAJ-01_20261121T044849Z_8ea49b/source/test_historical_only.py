"""Scratch-only historical receipt smoke. No new rendering, YOLO, or dynamics."""
import hashlib
import importlib.util
import json
from pathlib import Path
import shutil
import sys
import tempfile

parent = Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-APPEARANCE-01_20261121T030414Z_133f92')
predict = Path(__file__).with_name('analyze_quality_trajectory.py')


def load(name,path):
    spec = importlib.util.spec_from_file_location(name,str(path))
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


a=load('audit_scratch',predict)
v=load('appearance_archived_adapter',parent/'source/worktree/simulation_validation/observation_pilot_vision.py')
real_cfg = a.read(parent/'configs/observation_vision.json')
assert parent.name.endswith('133f92')
with tempfile.TemporaryDirectory() as folder:
    root = Path(folder)
    (root/'runs').mkdir()
    (root/'configs').mkdir()
    shutil.copytree(parent/'raw/physical',root/'runs/N1')
    # The historical existing 859-step run is a code smoke only. Fix a window within its archived motion.
    config={'delivery_gap':{'start_source_step':328,'end_source_step_exclusive':828}}
    a.write(root/'configs/N1.json',config)
    a.write(root/'configs/experiment_protocol.json',{'scenarios':{'N1':{'status':'ADMITTED',
        'policy':a.ref(root,root/'configs/N1.json'),'gap':config['delivery_gap']}}})
    # Unit smoke omits the real launcher; imported frozen arrays/modules retain the original local identities.
    a.vision_adapter = lambda _: (v, real_cfg)
    out=root/'replays/N1'
    out.mkdir(parents=True)
    a.replay(root,'N1',out)
    seal=a.read(out/'prediction_seal.json')
    assert seal['native_exact_reconciliation']
    assert seal['branches']['native']['admitted_anchors']==9
    assert seal['branches']['assumed_detector_delivery_gap']['masked_scheduled_messages']==5
    orig=parent/'supervision/p4_evaluate'
    sup=root/'supervision/N1'
    shutil.copytree(orig/'supervision',sup/'supervision')
    frame_index=sup/'supervision/frames.jsonl'
    records=a.rows(frame_index)
    for record in records:
        record['frame_uid']=f"{record['run_id']}:RUN:{record['frame_id']}"
    frame_index.unlink()
    a.dump_rows(frame_index,records)
    a.write(sup/'supervision_summary.json',dict(index=a.ref(root,frame_index),
        prediction_seal=a.ref(root,out/'prediction_seal.json')))
    assessment=root/'results'
    assessment.mkdir()
    a.score(root,assessment,('N1',))
    result=a.read(assessment/'quality_summary.json')
    assert result['scenario_summary']['N1']['supervision_evaluated']==26
    assert result['scenario_summary']['N1']['recorded_robot_carton_contacts']==0
    assert result['scenario_summary']['N1']['branches']['assumed_detector_delivery_gap']['longest_no_new_detector_anchor_s']==1.2
print('PASS historical archive native reconciliation, one drop-window, held timestamps and paired score; scratch only')

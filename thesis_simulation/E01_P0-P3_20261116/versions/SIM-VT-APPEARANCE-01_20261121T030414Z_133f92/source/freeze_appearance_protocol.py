"""Freeze the bounded worktop surface intervention before any matrix inference."""
import argparse
import hashlib
import json
from pathlib import Path


def read(path):
    return json.loads(path.read_bytes())


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):
            h.update(chunk)
    return h.hexdigest()


def write(path,value):
    with path.open('x',encoding='utf-8') as stream:
        json.dump(value,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write('\n')


def freeze(root,evidence):
    cfg=read(root/'configs/observation_vision.json')
    scope=read(evidence)
    current=[float(x) for x in scope['actual_capture']['scene_worktop_rgba']]
    historic=[float(x) for x in scope['historical_target_rgba']]
    if len(current)!=4 or historic!=[0,0,0,1] or not all(0<=x<=1 for x in current):
        raise ValueError('Unexpected effective RGBA')
    histories=read(root/'configs/diagnostic_state_sources.json')['states']
    if [t['id'] for t in histories]!=['D0','D1','D2']:
        raise ValueError('Wrong prescribed state list')
    for state in histories:
        for ref in (state,state['baseline_rgb'],state['baseline_depth']):
            if sha(root/ref['path'])!=ref['sha256']:
                raise ValueError('Frozen input changed')
    if current[3]==historic[3]:
        options=[('A',current,'Current gray'),('B',historic,'Historical opaque black')]
        planned=[('A','B','RGB')]
    else:
        options=[('A',current,'Current gray · current alpha'),
                ('B',historic[:3]+current[3:],'Black · current alpha'),
                ('C',current[:3]+historic[3:],'Gray · historical alpha'),
                ('D',historic,'Historical opaque black')]
        planned=[('A','B','RGB'),('C','D','RGB'),('A','C','alpha'),('B','D','alpha')]
    declared={}
    equivalent={}
    conditions=[]
    folder=root/'configs/appearances'
    folder.mkdir()
    for name,rgba,label in options:
        key=tuple(rgba)
        if key in declared:
            equivalent[name]=declared[key]
            continue
        declared[key]=name
        p=folder/(name+'.json')
        write(p,dict(schema=1,condition_id=name,rgba=rgba,
            model_sha256=cfg['model_sha256'],renderer_sha256=cfg['dependencies']['renderer']['sha256'],
            geom_name='carton_work_support_geom',scope='renderer_only'))
        conditions.append(dict(id=name,label=label,rgba=rgba,
            appearance_config={'path':p.relative_to(root).as_posix(),'sha256':sha(p)}))
    reference_condition=declared[tuple(historic)]
    pair_rules=[]
    for a,b,factor in planned:
        a,b=equivalent.get(a,a),equivalent.get(b,b)
        item=dict(before=a,after=b,factor=factor)
        if a!=b and item not in pair_rules:
            pair_rules.append(item)
    cells=[dict(cell_id=s['id']+'__'+c['id'],state_id=s['id'],condition_id=c['id'])
           for s in histories for c in conditions]
    conditions_doc=dict(conditions=conditions,equivalent_conditions=equivalent,
             alpha_factor_distinct=current[3]!=historic[3], reference_condition=reference_condition)
    write(root/'configs/appearance_conditions.json',conditions_doc)
    write(root/'configs/protocol.json',
          dict(schema=1,task='SIM-VT-APPEARANCE-01',freeze_before_inference=True,states=histories,
               conditions=conditions,cells=cells,paired_contrasts=pair_rules,baseline_condition='A',
               reference_condition=reference_condition,reference_state='D0',
               reference_cell='D0__'+reference_condition,static_iou_min=.50,
               alpha_factor_distinct=conditions_doc['alpha_factor_distinct'],equivalent_conditions=equivalent,
               max_unique_cells=12 if current[3]!=historic[3] else 6,
               current_effective_rgba=current,historical_effective_rgba=historic,
               rendered_optics_receipt={'path':evidence.relative_to(root).as_posix(),'sha256':sha(evidence)},
               frozen_algorithms={'vision_config_sha256':sha(root/'configs/observation_vision.json'),
                 'weight_sha256':cfg['dependencies']['weights']['sha256'],
                 'renderer_sha256':cfg['dependencies']['renderer']['sha256']},
               physical_protocol=dict(max_physical_trials=1,measured_steps_max=859,
                 reference_trajectory_sha256=sha(root/'plans/reference_trajectory.json'),
                 source_snapshot_sha256=sha(root/'evidence/observed_start.json'),
                 model_sha256=cfg['model_sha256'],runs_require_fresh_index_zero=True,
                 stop_before_writes_if_no_fresh_anchor=True),
               order='state-major, then appearance order, every frozen cell is evaluated',
               truth_scope='separate sealed-predictions offline process only'))
    print(f"Frozen {len(cells)} initially unique cells, predeclared reference D0__{reference_condition}")


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--effective',type=Path,required=True)
    a=p.parse_args()
    freeze(a.root.resolve(),a.effective.resolve())

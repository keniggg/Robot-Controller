"""Audit the support asset provenance and exact r1583 NativeMoveIt request set."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET


def reference(path):
    path=Path(path).resolve(strict=True)
    h=hashlib.sha256()
    with path.open('rb') as stream:
        for piece in iter(lambda:stream.read(1024*1024),b''):
            h.update(piece)
    return dict(path=str(path),sha256=h.hexdigest())


def read(path):
    return json.loads(Path(path).read_text())


def checked(ref):
    path=Path(ref['path'])
    if reference(path)['sha256']!=ref['sha256']:
        raise ValueError(f'historical source identity mismatch: {path}')
    return path


def support(xml):
    root=ET.parse(xml)
    body=root.find("./worldbody/body[@name='detected_support']")
    return dict(body=body.attrib, geom=body.find("./geom[@name='detected_support_plane']").attrib,
                excludes=[child.attrib for child in root.findall('./contact/exclude')])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--research-release',type=Path,required=True)
    parser.add_argument('--reuse',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    source=args.reuse/'audit/source_identity_and_milestones.json'
    r1583=read(source)['milestones']['physical_runs']['1583']
    run=Path(r1583['full_task_root'])
    plan=checked(r1583['plan'])
    model=checked(r1583['model'])
    gate=read(plan)
    static_manifest=checked(gate['static_manifest'])
    source_static=read(static_manifest)
    inspection=checked(source_static['source_inspection'])
    recorded_state=checked(read(inspection)['source_recorded_state'])
    pilot=recorded_state.parent
    basis=pilot/'private_scene_truth.json'
    bench=read(basis)
    pilot_manifest=pilot/'scene/manifest.json'
    count=Counter()
    native=run/'physics/production_graph/native_moveit'
    path=native/'queries.jsonl'
    with path.open() as stream:
        for line in stream:
            row=json.loads(line)
            q=row['request']
            count['all']+=1
            count['objects_empty']+=q.get('objects')==[]
            count['objects_nonempty']+=bool(q.get('objects'))
            count['no_objects_key']+='objects' not in q
            count['operation_'+q['operation']]+=1
    twin=run/'physics/production_graph/twin_boundary/request_001.json'
    twin_support=read(twin)['support_plane']
    provenance_file=native/'provenance.json'
    provenance=read(provenance_file)
    bind=read(args.research_release/'configs/source_binding.json')
    current=Path(read(checked(bind['baseline_fcl_receipt']))['inputs']['model']['path'])
    result=dict(schema=1, milestone='r1583/source1562',
                prior_original_30_pass=r1583['original30_checks_passed'],
                prior_milestone_source=reference(source), historical_plan=reference(plan),
                historical_native_requests=reference(path), historical_native_counts=dict(count),
                native_provenance=reference(provenance_file),
                historical_native_robot={k:provenance[k] for k in ('robot','srdf','build')},
                historical_model=reference(model), current_model=reference(current),
                model_support_r1583=support(model), model_support_carton=support(current),
                historical_base_mesh=reference(model.parent/'assets/base_link.STL'),
                current_base_mesh=reference(current.parent/'assets/base_link.STL'),
                historical_twin_request=reference(twin), historical_twin_support=twin_support,
                historical_twin_scope='sensor estimate for MuJoCo prediction; separate from NativeMoveIt queries',
                source_static_manifest=reference(static_manifest), source_static_inspection=reference(inspection),
                source_synthetic_state=reference(recorded_state), source_synthetic_truth=reference(basis),
                source_synthetic_manifest=reference(pilot_manifest), support_source_kind=bench['source_kind'],
                original_support=bench['support_plane'],
                source_synthetic_fixture=read(pilot_manifest)['fixture'],
                explicit_identical_plane_carton_fcl_pass_evidence=False,
                install_fixture_identity_established=False, current_release_written=False)
    with args.output.open('x',encoding='utf-8') as out:
        json.dump(result,out,ensure_ascii=False,indent=2)
        out.write('\n')
    print(dict(count=count, source_kind=bench['source_kind'], support=bench['support_plane']))


if __name__=='__main__':
    main()

"""Prepare one diagnostic A derivative with one declared numerical factor.

No physics steps, controller, task, qualification or publication is started.
The source and material values remain immutable. The later bounded rollout
uses the existing evaluator and records this numerical-model intervention.
"""
import argparse
from copy import deepcopy
import json
import os
from pathlib import Path
import shutil
import uuid
import xml.etree.ElementTree as ET

from .a_dynamic_model import load_engine
from .evidence import reference, write_new


def derive_xml(source, factor='multiccd'):
    root = ET.fromstring(source)
    options = root.findall('option')
    if len(options) != 1:
        raise ValueError('exactly one existing option element required')
    option = options[0]
    if factor == 'noslip3':
        if option.get('noslip_iterations', '0') != '0':
            raise ValueError('baseline noslip_iterations must be zero')
        option.set('noslip_iterations', '3')
        return ET.tostring(root, encoding='unicode')
    if factor != 'multiccd':
        raise ValueError('unsupported numerical diagnostic factor')
    flags = option.findall('flag')
    if len(flags) > 1:
        raise ValueError('ambiguous option flags')
    flag = flags[0] if flags else ET.SubElement(option, 'flag')
    if flag.get('multiccd', 'disable') != 'disable':
        raise ValueError('baseline multiccd must be disabled')
    flag.set('multiccd', 'enable')
    return ET.tostring(root, encoding='unicode')


def compare_compiled(np, mj, before, after, factor='multiccd'):
    """Every exposed compiled numeric field must match except this one bit."""
    changed, checked = [], []
    bit = int(mj.mjtEnableBit.mjENBL_MULTICCD)
    for prefix, a, b in (('model', before, after), ('option', before.opt, after.opt)):
        for name in dir(a):
            if name.startswith('_'):
                continue
            old, new = getattr(a, name), getattr(b, name)
            if not isinstance(old, (int, float, np.ndarray)):
                continue
            key = prefix+'.'+name
            checked.append(key)
            if not np.array_equal(old, new):
                changed.append(key)
    if factor == 'multiccd':
        valid = (changed == ['option.enableflags'] and not before.opt.enableflags & bit
                 and after.opt.enableflags == before.opt.enableflags | bit)
    elif factor == 'noslip3':
        valid = (changed == ['option.noslip_iterations'] and before.opt.noslip_iterations == 0
                 and after.opt.noslip_iterations == 3)
    else:
        valid = False
    if not valid:
        raise ValueError('unexpected compiled differences: '+repr(changed))
    return dict(checked_numeric_fields=checked, changed_numeric_fields=changed,
                enableflags_before=int(before.opt.enableflags),
                enableflags_after=int(after.opt.enableflags), multiccd_bit=bit,
                noslip_iterations_before=int(before.opt.noslip_iterations),
                noslip_iterations_after=int(after.opt.noslip_iterations))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-scene', type=Path, required=True)
    parser.add_argument('--factor', choices=['multiccd', 'noslip3'], default='multiccd')
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel isolation required')
    mj, np, _engine = load_engine()
    if mj.__version__ != '3.2.3':
        raise ValueError('MuJoCo 3.2.3 required')
    source = args.source_scene
    manifest_path = source/'manifest.json'
    manifest = json.loads(manifest_path.read_bytes())
    if manifest.get('hardware_connected') is not False or manifest['model_sha256'] != reference(source/'model.xml')['sha256']:
        raise ValueError('source scene identity or isolation mismatch')
    for name, expected in manifest['files'].items():
        path = source/name
        if source.resolve() not in path.resolve().parents or reference(path)['sha256'] != expected:
            raise ValueError('invalid source asset: '+name)
    root = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    scene = root/'scene'; (scene/'assets').mkdir(parents=True)
    for name, expected in manifest['files'].items():
        if name.startswith('assets/'):
            target = scene/name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(source/name, target)
            if reference(target)['sha256'] != expected:
                raise ValueError('asset copy differs')
    (scene/'model.xml').write_text(derive_xml((source/'model.xml').read_text(), args.factor))
    original = mj.MjModel.from_xml_path(str(source/'model.xml'))
    model = mj.MjModel.from_xml_path(str(scene/'model.xml'))
    comparison = compare_compiled(np, mj, original, model, args.factor)
    frames = json.loads((source/'frames.json').read_bytes())
    if not frames:
        raise ValueError('source initialization required')
    frame = deepcopy(frames[0])
    spec = int(mj.mjtState.mjSTATE_INTEGRATION)
    size = mj.mj_stateSize(model, spec)
    if manifest['state_spec'] != spec or manifest['state_size'] != size or len(frame['state']) != size:
        raise ValueError('source state layout differs')
    data = mj.MjData(model)
    mj.mj_setState(model, data, np.array(frame['state'], dtype=float), spec)
    mj.mj_forward(model, data)
    values = np.empty(size); mj.mj_getState(model, data, values, spec)
    if not np.isfinite(values).all():
        raise ValueError('nonfinite derived initialization')
    run_id = 'mujoco-'+uuid.uuid4().hex
    model_ref = reference(scene/'model.xml')
    frame.update(run_id=run_id, model_sha256=model_ref['sha256'], state=values.tolist(),
                 sequence=0, cycle=0, phase='numerical_diagnostic_initialization',
                 simulation_time_sec=float(data.time), contact_count=int(data.ncon),
                 mode='between_live_cycles', real_mj_step_calls=0)
    frame.pop('telemetry', None)
    write_new(scene/'frames.json', [frame])
    manifest.update(run_id=run_id, model_sha256=model_ref['sha256'],
        nq=int(model.nq), nv=int(model.nv), nu=int(model.nu), state_spec=spec, state_size=int(size),
        frames_scope='one real derived initialization; zero mj_step; no replay represented as live',
        numerical_diagnostic_only=True, full_autonomous_grasp=False,
        numerical_diagnostic=dict(factor=args.factor,
            baseline='disable' if args.factor == 'multiccd' else 0,
            variant='enable' if args.factor == 'multiccd' else 3,
            parent_numerical_diagnostic=manifest.get('numerical_diagnostic'),
            source_manifest=reference(manifest_path), source_model=reference(source/'model.xml'),
            scope='numerical contact representation only; not calibrated or task-qualified'),
        files={'model.xml':model_ref['sha256'], 'frames.json':reference(scene/'frames.json')['sha256'],
               **{n:h for n,h in manifest['files'].items() if n.startswith('assets/')}})
    write_new(scene/'manifest.json', manifest)
    result = dict(schema=1, run_id=run_id, source_manifest=reference(manifest_path),
        model=model_ref, manifest=reference(scene/'manifest.json'), compiled_comparison=comparison,
        real_mj_step_calls=0, material_and_controller_parameters_changed=False,
        numerical_option_changed=True, gate_qualification_eligible=False, full_task_success=None,
        hardware_connected=False, source_unchanged=reference(source/'model.xml') == manifest['numerical_diagnostic']['source_model'],
        documentation='https://mujoco.readthedocs.io/en/3.2.3/modeling.html#solver-settings',
        numerical_tradeoff=('experimental multiple-contact convex detection' if args.factor == 'multiccd' else
            'NoSlip friction-only postprocessing changes the numerical contact formulation; no physical calibration or universal sticking claim'))
    write_new(root/'results.json', result)
    print(json.dumps(dict(model=model_ref, compared_fields=len(comparison['checked_numeric_fields']),
                          changed=comparison['changed_numeric_fields'])))


if __name__ == '__main__':
    main()

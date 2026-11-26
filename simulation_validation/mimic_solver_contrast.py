"""User-approved, simulation-only A mimic reference-time comparison.

Exactly one equality solref changes from the default 20 ms to two original
2 ms steps, with damping ratio one. All other compiled values must agree.
This numerical assumption is not a hardware calibration or motion authority.
"""
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from .a_model_semantics import URDF, URDF_SHA
from .evidence import checked_path, reference, write_new

POLICY='a_mimic_two_step_reference_v1'
NAME='A_urdf_finger_mimic'
ATTRIBUTES=dict(name=NAME,joint1='left_finger',joint2='right_finger',polycoef='0 -1 0 0 0')


def derive_xml(source,timestep_sec):
    if type(timestep_sec) not in (int,float) or timestep_sec!=.002:
        raise ValueError('approved unchanged 2 ms model required')
    root=ET.fromstring(source)
    equality=root.find('equality')
    if (equality is None or len(equality)!=1 or equality[0].tag!='joint'
            or equality[0].attrib!=ATTRIBUTES or root.findall('.//default/equality')):
        raise ValueError('original single default A URDF mimic equality required')
    equality[0].set('solref','0.004 1')
    return ET.tostring(root,encoding='unicode')


def numeric_values(owner,np):
    result={}
    for key in dir(owner):
        if key.startswith('_'):continue
        value=getattr(owner,key)
        if isinstance(value,(int,float,np.ndarray)):
            result[key]=np.array(value,copy=True)
    return result


def check_compiled(before,after,mj,np):
    if (before.neq!=1 or after.neq!=1 or before.opt.timestep!=.002
            or before.opt.integrator!=mj.mjtIntegrator.mjINT_IMPLICITFAST):
        raise ValueError('approved A numerical profile required')
    eq=mj.mj_name2id(before,mj.mjtObj.mjOBJ_EQUALITY,NAME)
    if eq!=0 or mj.mj_name2id(after,mj.mjtObj.mjOBJ_EQUALITY,NAME)!=eq:
        raise ValueError('mimic equality identity changed')
    a,b=numeric_values(before,np),numeric_values(after,np)
    if set(a)!=set(b):raise ValueError('compiled model schema changed')
    changed=[key for key in a if not np.array_equal(a[key],b[key])]
    if (changed!=['eq_solref'] or not np.array_equal(before.eq_solref,[[.02,1.]])
            or not np.array_equal(after.eq_solref,[[.004,1.]])):
        raise ValueError('model changed outside the one approved equality reference: '+str(changed))
    ao,bo=numeric_values(before.opt,np),numeric_values(after.opt,np)
    if set(ao)!=set(bo) or any(not np.array_equal(ao[k],bo[k]) for k in ao):
        raise ValueError('original physics/solver options changed')
    return dict(changed_compiled_fields=changed,compared_compiled_fields=sorted(a),
        compared_solver_options=sorted(ao),before_eq_solref=before.eq_solref.tolist(),
        after_eq_solref=after.eq_solref.tolist())


def install(context,output):
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('explicit kernel-isolated model comparison required')
    if reference(URDF)['sha256']!=URDF_SHA:
        raise ValueError('approved A URDF changed')
    mimic=ET.parse(URDF).find(".//joint[@name='left_finger']/mimic")
    if mimic is None or mimic.attrib!=dict(joint='right_finger',multiplier='-1',offset='0'):
        raise ValueError('unsupported A mechanical mimic mapping')
    output=Path(output);scene=Path(context['scene'])
    model=context['model'];mj=context['mj'];np=context['np']
    path=scene/'model.xml';before=path.read_text()
    candidate=derive_xml(before,float(model.opt.timestep))
    before_path=output/'model_before_mimic_solver_contrast.xml'
    after_path=output/'model_after_mimic_solver_contrast.xml'
    with before_path.open('x') as stream:stream.write(before)
    temporary=scene/'model_mimic_candidate.xml'
    with temporary.open('x') as stream:stream.write(candidate)
    after=mj.MjModel.from_xml_path(str(temporary))
    audit=check_compiled(model,after,mj,np)
    with after_path.open('x') as stream:stream.write(candidate)
    record=write_new(output/'mimic_solver_contrast.json',dict(
        kind=POLICY,implementation=reference(__file__),urdf=reference(URDF),
        before_model=reference(before_path),after_model=reference(after_path),
        factor='two unchanged simulation steps',time_constant_sec=.004,damping_ratio=1.,
        physical_state_initialized=False,hardware_calibrated=False,execution_authority=False,
        scope='one approved equality reference change before unchanged camera/world derivations',**audit))
    # Commit only after the complete compilation comparison succeeds.
    os.replace(temporary,path)
    context['model']=after
    context['manifest']['model_sha256']=reference(path)['sha256']
    context['manifest']['files']['model.xml']=reference(path)['sha256']
    context['manifest']['mimic_solver_contrast']=record
    return record


def validate_audit(record,model,mj,np):
    audit=json.loads(checked_path(record).read_bytes())
    if (audit.get('kind')!=POLICY or audit.get('implementation')!=reference(__file__)
            or audit.get('urdf')!=reference(URDF) or audit.get('hardware_calibrated') is not False
            or audit.get('execution_authority') is not False
            or audit.get('changed_compiled_fields')!=['eq_solref']):
        raise ValueError('approved mimic comparison provenance changed')
    before=checked_path(audit['before_model']).read_text()
    after=checked_path(audit['after_model']).read_text()
    if derive_xml(before,.002)!=after:
        raise ValueError('mimic comparison changed outside approved XML derivation')
    eq=mj.mj_name2id(model,mj.mjtObj.mjOBJ_EQUALITY,NAME)
    if (eq!=0 or model.neq!=1 or model.opt.timestep!=.002
            or model.opt.integrator!=mj.mjtIntegrator.mjINT_IMPLICITFAST
            or not np.array_equal(model.eq_solref,[[.004,1.]])
            or not np.array_equal(model.eq_data[eq,:5],[0.,-1.,0.,0.,0.])):
        raise ValueError('current model does not implement the approved mimic comparison')
    return audit

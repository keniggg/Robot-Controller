"""Build a fresh zero-time collision-query source. No dynamics or renderer."""
import hashlib
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT.parent / 'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
WORK = ROOT / 'source_snapshot/native_platform'
BUILD = ROOT / 'source_snapshot/native_build'
B0 = BASE / 'source_snapshot/native_independent'
MODEL = BASE / 'models/frozen_scene/model.xml'
SCENE = BASE / 'configs/independent_init_scene.json'
CHECKPOINT = ROOT / 'configs/native_static_initial.json'
CONF = ROOT.parent / 'SIM-VT-FIXTURE-02_20261119T095348Z_f41a80/plans/native_stationary/native/native_configuration.json'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def save(path, obj):
    with path.open('x', encoding='utf-8') as stream:
        json.dump(obj, stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write('\n')


def ref(path):
    return dict(path=str(path), sha256=sha(path))


def model_and_nominal():
    os.environ['MUJOCO_GL'] = 'disable'
    sys.path.insert(0, read(BASE / 'configs/observation_vision.json')['mujoco_path'])
    import mujoco as mj
    import numpy as np
    mjcf_digest = 'f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57'
    assert mj.__version__ == '3.2.3' and sha(MODEL) == mjcf_digest
    scene = read(SCENE)
    m = mj.MjModel.from_xml_path(str(MODEL))
    d = mj.MjData(m)
    mj.mj_resetData(m, d)
    q = scene['initial_arm_joint_positions_rad']
    opening = scene['initial_opening_m']
    names = ['Joint%d' % j for j in range(1, 7)] + ['left_finger', 'right_finger']
    robot = np.array(q + [-opening / 2, opening / 2])
    offsets = [int(m.jnt_qposadr[m.joint(name).id]) for name in names]
    assert offsets == list(range(8)) and m.nu == 8 and m.nq == 15 and m.nv == 14
    d.qpos[offsets] = robot
    d.ctrl[:] = robot
    k = int(m.jnt_qposadr[m.joint('diagnostic_target_free').id])
    d.qpos[k:k+7] = scene['private_object_position_m'] + scene['private_object_quaternion_wxyz']
    mj.mj_forward(m, d)
    return mj, np, m, d, names


def prepare_state():
    mj, np, m, d, names = model_and_nominal()
    assert (d.qvel == 0).all() and d.time == 0
    assert np.all(d.ctrl >= m.actuator_ctrlrange[:,0]) and np.all(d.ctrl <= m.actuator_ctrlrange[:,1])
    world = []
    for obj, geom in [('diagnostic_target','target_obb'), ('observed_support','fixed_base_mount_geom'), ('carton_work_support','carton_work_support_geom')]:
        i = m.geom(geom).id
        transform = np.eye(4)
        transform[:3,:3] = d.geom_xmat[i].reshape(3,3)
        transform[:3,3] = d.geom_xpos[i]
        world.append(dict(id=obj, type='box', size=(2*m.geom_size[i]).tolist(), transform=transform.ravel().tolist()))
    state = np.empty(mj.mj_stateSize(m, mj.mjtState.mjSTATE_INTEGRATION))
    mj.mj_getState(m, d, state, mj.mjtState.mjSTATE_INTEGRATION)
    assert len(state) == 146
    contact = [[int(c.geom1),int(c.geom2),float(c.dist),int(c.efc_address)] for c in d.contact]
    support = {m.geom('target_obb').id, m.geom('carton_work_support_geom').id}
    support_contacts = [c for c in contact if set(c[:2]) == support]
    save(CHECKPOINT, dict(kind='fresh_zero_step_geometry_query_only', source_step=0, simulation_time_s=0.0,
        state=state.tolist(), qpos=d.qpos.tolist(), qvel=d.qvel.tolist(), ctrl=d.ctrl.tolist(),
        model_sha256=sha(MODEL), world_objects=world, robot_named_qpos=dict(zip(names,d.qpos[:8].tolist())),
        sim_source_id=ROOT.name+'_zero_time_geometry_only', mj_step_count=0, restored_prior_state=False,
        stationary_support_qualified=False, dynamic_start_qualified=False, target_support_contact_rows=support_contacts,
        all_contacts_geom_id_pair_distance_m_efc_address=contact, nominal_source=ref(SCENE), model=ref(MODEL)))


def build_native():
    BUILD.mkdir()
    archive = read(B0/'build_receipt.json')
    cpp = BASE / archive['source']['path']
    assert sha(cpp) == archive['source']['sha256']
    code = cpp.read_text()
    pairs = [('00b5668d081d51312229c7e9213335aa89ac4907482dfadd5e62a7bc14af50f2',sha(CHECKPOINT)),
        ('archived.get<unsigned>("source_step")==128 && archived.get<double>("simulation_time_s")==0.25600000000000017',
         'archived.get<unsigned>("source_step")==0 && archived.get<double>("simulation_time_s")==0.0')]
    for a,b in pairs:
        assert code.count(a) == 1
        code = code.replace(a,b)
    newcpp = BUILD / 'native_static.cpp'
    newcpp.write_text(code)
    obj = BUILD / 'native_static.o'
    exe = BUILD / 'native_static'
    replacements = {str(cpp):str(newcpp),str(B0/'native_anchor_independent'):str(exe),str(B0/'obj/native_anchor.o'):str(obj)}
    commands = []
    for n in [0,3]:
        command = [replacements.get(x,x) for x in archive['commands'][n]]
        commands.append(command)
        with (BUILD / ('build_%d.log'%n)).open('xb') as logfile:
            subprocess.run(command, cwd=BUILD,env={**os.environ,'TMPDIR':str(BUILD)},stdout=logfile,stderr=subprocess.STDOUT,check=True,timeout=200)
    save(BUILD / 'build.json', dict(original=ref(cpp), source=ref(newcpp), binary=ref(exe), commands=commands,
        frozen_transport_objects=[ref(B0/'obj'/x) for x in ('kdl_seeded_transport.o','chainiksolver_vel_mimic_svd.o')],
        exact_changes=pairs, source_fresh_geometry=ref(CHECKPOINT), original_native_config=ref(CONF),
        scope='strict byte-identical original native guard/mesh/world/solver logic apart from recorded source identity and step/time literals'))


def stage_isolation():
    pwork = BASE / 'source/native_worktree'
    copy_files = ['simulation_validation/__init__.py','simulation_validation/isolation.py','simulation_validation/child_bootstrap.py',
        '.runtime/integrated_import_audit.py','.runtime/integrated_offline_guard.py','tools/experiment_storage.py']
    for name in copy_files:
        target = WORK / name
        target.parent.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(pwork/name,target)
        assert sha(target) == sha(pwork/name)
    storage = read(pwork/'.runtime/experiment_storage.json')
    for name in ('experiment_root','archive_root','ros_log_root','maintenance_root'):
        storage['backends']['ssd'][name] = str(ROOT if name=='experiment_root' else ROOT/'plans')
    save(WORK / '.runtime/experiment_storage.json',storage)
    save(ROOT/'configs/native_source_provenance.json',dict(model=ref(MODEL),nominal=ref(SCENE),urdf=ref(BASE/'models/research/observed_state_measured_camera_collision.urdf'),
        srdf=ref(BASE/'models/research/alicia_original.srdf'), mesh=[ref(x) for x in sorted((MODEL.parent/'assets').iterdir()) if x.is_file()],
        original_storage=ref(pwork/'.runtime/experiment_storage.json'), original_settler=ref(BASE/'source/independent_init/launch_initial.py'),
        worker=ref(BASE/'source/worktree/simulation_validation/a_physics_worker.py'), original_mj_contact_guard=ref(BASE/'source/worktree/simulation_validation/trajectory_component.py'),
        original_isolation_sources={n:ref(pwork/n) for n in copy_files}, native_build=ref(BUILD/'build.json')))


if __name__ == '__main__':
    prepare_state()
    build_native()
    stage_isolation()


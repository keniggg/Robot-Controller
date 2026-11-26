"""Use the archived combined-worker runtime and the scoped original worker dispatch."""
import importlib.util,json,os,sys,time,traceback
from pathlib import Path
D=Path(__file__).resolve().parents[1]
S=D/'source_snapshot'
P=D.parent/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
def save(name,item):
    with (out/name).open('x') as f:json.dump(item,f,indent=2,ensure_ascii=False)
def main():
    assert os.environ['INTEGRATED_SANDBOX']=='1'
    legacy=P/'source/worktree'
    sys.path[:0]=list(map(str,(S,legacy,legacy/'tools',legacy/'src/alicia_grasp_modes/src',legacy/'src/alicia_flexible_grasp_supervisor/src',legacy/'devel/lib/python3/dist-packages')))
    import simulation_validation
    if str(legacy/'simulation_validation') not in simulation_validation.__path__:
        simulation_validation.__path__.insert(0,str(legacy/'simulation_validation'))
    from wrist_capture import prepare_capture_runtime
    cfg=prepare_capture_runtime(P)
    from simulation_validation import observation_pilot_vision as vision
    vision.use_local_caches(out)
    import importlib
    versions={n:importlib.import_module(n).__version__ for n in ['numpy','cv2','torch','mujoco','ultralytics','matplotlib']}
    assert versions=={'numpy':'1.24.4','cv2':'4.13.0','torch':'2.4.1+cpu','mujoco':'3.2.3','ultralytics':'8.4.80','matplotlib':'3.7.5'},versions
    sp=importlib.util.spec_from_file_location('simulation_validation.obspose_dispatch',S/'obspose_dispatch.py')
    dispatch=importlib.util.module_from_spec(sp)
    sys.modules[sp.name]=dispatch
    sp.loader.exec_module(dispatch)
    save('combined_bootstrap.json',dict(pid=os.getpid(),versions=versions,monotonic_ns=time.monotonic_ns(),hardware=False,model=cfg['model_sha256']))
    sys.argv=[str(S/'obspose_dispatch.py'),'--research-obspose']
    return dispatch.main()
if __name__=='__main__':
    try:ret=main()
    except Exception as exc:
        save('bootstrap_or_worker_exception.json',dict(error=str(exc),traceback=traceback.format_exc(),monotonic_ns=time.monotonic_ns()))
        raise
    raise SystemExit(ret)

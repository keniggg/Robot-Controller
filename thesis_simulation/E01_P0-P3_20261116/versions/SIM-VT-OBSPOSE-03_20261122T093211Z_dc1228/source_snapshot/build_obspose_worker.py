"""Bind the original observation worker's restore/guards to one independent no-contact protocol."""
from pathlib import Path
import hashlib, json
D=Path(__file__).resolve().parents[1]; S=D/'source_snapshot'
P=D.parent/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
w=P/'source/worktree/simulation_validation'
def main():
    dispatch=(w/'a_physics_worker.py').read_text()
    new=dispatch.replace("    if handoff or observation or contact_coobs:","    obspose = '--research-obspose' in sys.argv[1:]\n    if handoff or observation or contact_coobs or obspose:").replace('sum((handoff, observation, contact_coobs))','sum((handoff, observation, contact_coobs, obspose))').replace('        if contact_coobs:\n','        if obspose:\n            from obspose_worker import run\n        elif contact_coobs:\n',1)
    assert new!=dispatch and 'from obspose_worker import run' in new and new.count('def original_owner_step')==1
    (S/'obspose_dispatch.py').write_text(new)
    original=(w/'research_observation_pilot.py').read_text()
    def between(a,b):
        assert original.count(a)==1 and original.count(b)==1
        return original[original.index(a):original.index(b)]
    restore=between("    model = mj.MjModel.from_xml_path", "    frozen_refs = reference_list")
    geometry=between("    owner = engine.MujocoDigitalTwinBackend","    def identity():")
    physical=between("    def row(reference_index", "    # Solved force is a derived measurement")
    code=(S/'obspose_worker_head.pyinc').read_text()+restore+geometry+(S/'obspose_identity.pyinc').read_text()+physical+(S/'obspose_worker_tail.pyinc').read_text()
    compile(code,'obspose_worker.py','exec')
    (S/'obspose_worker.py').write_text(code)
    sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    result=dict(original_observation_source=str(w/'research_observation_pilot.py'),original_observation_sha=sha(w/'research_observation_pilot.py'),
                original_dispatch_source=str(w/'a_physics_worker.py'),original_dispatch_sha=sha(w/'a_physics_worker.py'),
                extracted_restore_guard_sha=[hashlib.sha256(x.encode()).hexdigest() for x in (restore,geometry,physical)],
                dispatch_sha=sha(S/'obspose_dispatch.py'),adapter_sha=sha(S/'obspose_worker.py'),
                role='Unchanged source spans for original exact restore, fixture/CAD, aperture, contact, platform and bound checks. New protocol identity/source/phase and stationary exposure scheduler. Unique original worker callbacks own all plant steps and writes.')
    (D/'audit/worker_binding.json').write_text(json.dumps(result,indent=2)+'\n')
if __name__=='__main__':main()

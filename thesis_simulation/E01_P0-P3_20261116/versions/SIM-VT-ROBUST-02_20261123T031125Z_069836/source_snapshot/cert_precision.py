"""Common endpoint-limited refinement using finalized native leg times. Only the signed box is queried."""
import os,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
import cert_proof as proof
from cert_native import *
FINAL=D/'candidate_paths/legs.json'
FLOOR=(3.345505-.100000)/1000
if __name__=='__main__':
    mode,name=sys.argv[1:3]
    if mode=='launch':
        launch('precision_'+name,Path(__file__).resolve(),[name],deps()+[HERE/'cert_stations.py',HERE/'cert_proof.py',FINAL])
    else:
        assert os.environ.get('INTEGRATED_SANDBOX')=='1'
        d=read(FINAL)['candidates'][name];q=np.asarray(d['waypoints_q8']);assert np.all(q[:,6:]==[-.025,.025])
        out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT']);proof.GOAL=FLOOR
        result=proof.verify_category(out,name,'signed_box',q[:,:6],d['leg_names'],d['durations_s'],{})
        save(out/'refinement_summary.json',dict(leg_source=ref(FINAL),trajectory_identity=ref(D/d['trajectory_path']),reference_times=d['durations_s'],cell_center_budget=75000,
            family=name,goal_m=FLOOR,limit_evidence='shared A endpoint 3.345505 mm direct upper bound, minus 0.100000 mm targeted resolution',
            result=ref(out/'signed_box/result.json'),whole_domain_positive=result['pass_positive'],derived_lower_m=result['minimum_complete_by_field_m'],unresolved=result['unresolved_leaves']))


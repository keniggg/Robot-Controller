"""Bind every diagnostic request to this version's restored q8, independent q8 archive and frozen method B row."""
import numpy as np
from fcl_inputs import *
def prepare_inputs(receipt):
    source=read(receipt)
    if not(source.get('p2_pass') is True and source.get('p3_pass') is True):
        raise RuntimeError('CURRENT_P2_OR_P3_NOT_VERIFIED')
    # The single extraction point for measured or S fingers is the new, full restore receipt.
    q=list(map(float,source['q8']))
    assert len(q)==8 and np.isfinite(q).all()
    observed=read(ROLES['frozen_scene'])
    assert bits(source['carton_free_qpos'])==bits(observed['carton_free_qpos'])
    assert bits(q)==bits([observed['robot_named_qpos'][n] for n in NAMES])==bits(observed['qpos'][:8])
    legs=read(ROLES['geometry'])['candidates']['B']
    refsha=sha(ROLES['trajectory_B']);assert legs['trajectory_sha256']==refsha
    rows=[dict(id='source_actual',pose='source',condition='S',q8=q,q8_sha256_le=digestq(q),source_receipt=ref(receipt),native_elapsed_s=observed['simulation_time_s'],index=None)]
    with np.load(ROLES['trajectory_B']) as traj:
        assert traj['ref'].shape==(37617,8)
        for i,(pose,index) in enumerate(LEG.items()):
            nominal=traj['ref'][index].tolist()
            assert np.allclose(nominal,legs['waypoints_q8'][i],atol=1e-15,rtol=0) and nominal[6:]==[-.025,.025]
            for kind,full in [('N',nominal),('S',nominal[:6]+q[6:])]:
                rows.append(dict(id=pose+'_'+kind,pose=pose,condition=kind,q8=full,q8_sha256_le=digestq(full),
                    six_axis_source_sha256=refsha,finger_source='frozen_trajectory_B' if kind=='N' else 'current_full_restore_q8',
                    finger_source_sha256=refsha if kind=='N' else sha(receipt),elapsed_time_source='planned offline path',
                    native_elapsed_s=float(traj['t_s'][index]),index=index))
    assert len(rows)==7 and len({r['id'] for r in rows})==7
    return rows


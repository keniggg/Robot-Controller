"""Independent FK interval spot checks and mechanical power at the first branched native boundaries."""
from shared import *

def main():
    eq,path=design();e=energy_functions()
    import numpy as np
    g=read(ROOT/'interval_transition/new_edges.json')
    energy=read(ROOT/'soft_constraint_energy/final_energy_certificate.json')
    assert energy['identities']==ids(eq)
    f=np.load(ROOT/'soft_constraint_energy/final_edge_bounds.npz',allow_pickle=False)
    prior=read(B/'soft_constraint_energy/whole_domain_storage.json')
    records=[]
    for ed in g['steps']:
        e.qref[:]=[e.exact(z) for z in ed['reference']]
        start=dict(q=ed['q0'],v=ed['v0']);end=dict(q=ed['q1'],v=ed['v1'])
        ea=e.energy(start);eb=e.energy(end)
        # The same physical soft storage at identical positions cancels identically.
        # Else use the independently certified differential bound for soft storage.
        ix=ed['source_sim_step'];final=ed['reference_rows'][-1]
        row=f['normal'][ix] if final==ix else f['frozen'][final,ix-final]
        dsoft=e.exact(0) if start['q']==end['q'] else e.iv.mpf([e.exact(-row[4]).a,e.exact(row[4]).b])
        de=sum(eb[k]-ea[k] for k in ('kinetic','gravity','spring'))+dsoft
        tight=e.enclose(de)
        plo=max(float(tight[0]),float(row[0]));phi=min(float(tight[1]),float(row[1]))
        assert plo<=phi and e.enclose(eb['kinetic'])[0]<=row[2]
        jv=sum(ed['v0'][6:]);lam=float(ed['lambda_native'][0]) if isinstance(ed['lambda_native'],list) else float(ed['lambda_native'])
        M=np.zeros((8,8));e.mj.mj_fullM(e.m,M,np.array(ed['M_packed']))
        J=np.r_[np.zeros(6),1.,1.]
        z=np.linalg.solve(M,J)
        reg=float(ed['eq_impedance_R'][0]) if isinstance(ed['eq_impedance_R'],list) else float(ed['eq_impedance_R'])
        free=-float(z@np.array(ed['qfrc_smooth']))/(float(J@z)+reg)
        gb=float(z@np.array(ed['qfrc_bias']))/(float(J@z)+reg)
        servo=-float(z@np.array(ed['qfrc_actuator']))/(float(J@z)+reg)
        records.append(dict(start_step=ix,branch=ed['branch'],final_ref_row=final,
          kinetic_at_end_J=e.enclose(eb['kinetic'])[1],original_native_scalar_constraint_N=lam,
          e_dot_m_s=jv,actual_constraint_generalized_power_W=lam*jv,
          free_motion_lambda_N=free,free_bias_lambda_N=gb,free_actuation_lambda_N=servo,cross_power_W=free*jv,
          actual_servo_power_W=float(np.dot(ed['qfrc_actuator'],ed['v0'])),
          boundary_J_lower=plo,boundary_J_upper=phi,strict_positive_part_upper_J=max(0.,phi),
          fixed_reference_work_inside_edge_J=0.,new_native_steps=0))
    rows('soft_constraint_energy/first_branched_energy_power.csv',records)
    print('first branched energy/power cases',len(records))
if __name__=='__main__':main()

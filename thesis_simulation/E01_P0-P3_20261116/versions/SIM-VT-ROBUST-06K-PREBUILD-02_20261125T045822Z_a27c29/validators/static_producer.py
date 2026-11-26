"""Future isolated, already-attested MuJoCo 3.2.3 context only. No model loader/step.
A caller must supply the verified model object, private data and frozen reference row.
This module has no command-line execution entry. Numerical convergence is not a proof
of full-domain invariance. A separately qualified positive build is required upstream.
"""
def equilibrium_state(mj,model,main_data,reference):
    import struct
    import numpy as np
    from scipy.optimize import least_squares
    if mj.__version__!='3.2.3' or any(getattr(mj,'get_mjcb_'+k)() is not None for k in ('control','passive','act_dyn','act_gain','act_bias','sensor','contactfilter','time')):
        raise ValueError('backend version or callback')
    spec=int(mj.mjtState.mjSTATE_INTEGRATION)
    if (model.nq,model.nv,model.nu,model.neq,model.nbody,model.nplugin,spec,mj.mj_stateSize(model,spec))!=(8,8,8,1,11,0,8191,108) or model.opt.timestep!=.002:
        raise ValueError('model dimensions or state specification')
    r=np.asarray(reference,dtype='<f8')
    if r.shape!=(8,) or not np.array_equal(r[6:],[-.02499,.02499]) or not np.isfinite(r).all():
        raise ValueError('frozen row zero')
    scratch=mj.MjData(model)
    lower,upper=np.asarray(model.jnt_range).T
    def vector(q):
        state=np.zeros(108);state[1:9]=q;state[25:33]=r;state[-1]=1.
        return state
    def residual(q):
        mj.mj_setState(model,scratch,vector(q),spec);mj.mj_forward(model,scratch)
        if scratch.time!=0 or scratch.ncon!=0 or scratch.nefc!=1 or not scratch.eq_active[0] or not np.isfinite(scratch.qacc).all():
            raise ValueError('unsupported constraint or dynamics at assessed state')
        return scratch.qacc.copy()
    sol=least_squares(residual,r,bounds=(lower,upper),xtol=1e-14,ftol=1e-14,gtol=1e-14,max_nfev=128)
    final=residual(sol.x)
    if not sol.success or max(abs(final))>=1e-8: # original 06C equilibrium/design.py
        raise ValueError('06C residual criterion')
    v=vector(sol.x)
    mj.mj_setState(model,main_data,v,spec)
    native=np.empty(108);mj.mj_getState(model,main_data,native,spec)
    if native.tobytes()!=v.tobytes(): raise ValueError('main state restore mismatch')
    return {'q8':sol.x.tolist(),'dq8':[0.]*8,'qacc_warmstart':[0.]*8,'qacc_residual':final.tolist(),
            'residual_norm_inf':float(max(abs(final))),'scratch_nfev':int(sol.nfev)},struct.pack('<108d',*native)

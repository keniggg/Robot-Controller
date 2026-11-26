"""Read-only validation of dimensions, domain membership, budgets and finite-source identities."""
from fractions import Fraction as F
from math import isfinite
def numerical_acceptance(mass,force,solver,gradient,pivot,step_terms,norm_reserve):
    """Bound magnitudes are in compiled units or in the registered scaled W norm."""
    if not all(isfinite(x) and x>=0 for x in [mass,force,gradient,*step_terms.values()]):
        return 'UNKNOWN_INPUT'
    if mass>1e-7:return 'MASS_TRANSFER_OUT_OF_RANGE'
    if force>1e-5:return 'FORCE_TRANSFER_OUT_OF_RANGE'
    if not isfinite(pivot) or pivot<=0:return 'LDL_PIVOT_UNPROVEN'
    if set(solver)!=set(('zero_direction','quotient','near_stationary')) or not all(solver.values()):
        return 'LINE_SEARCH_BRANCH_UNPROVEN'
    if gradient>=1e-8:return 'NEWTON_EXIT_UNPROVEN'
    if set(step_terms)!=set(('coefficient','solver','factor','qvel','qpos','warmstart')):
        return 'MISSING_ERROR_CHANNEL'
    if sum(map(F,step_terms.values()))>F(norm_reserve):return 'TOTAL_ERROR_EXCEEDS_RESERVE'
    return 'COMPONENT_CHECK_ONLY'
def source_roster(prefixes,branches,subcases):
    expected_b={(k,p) for k in range(247) for p in range(2) if k+p<247}
    if len(prefixes)!=247 or set(prefixes)!=set(range(247)):return 'PREFIX_KEYS'
    if len(branches)!=493 or set(branches)!=expected_b:return 'REFERENCE_TIMINGS'
    if len(subcases)!=986 or set(subcases)!={(k,p,off) for k,p in expected_b for off in (0,1)}:return 'IN_FLIGHT_KEYS'
    return 'FINITE_IDENTITIES_ONLY'
def value(z,P):
    nz=[i for i,y in enumerate(z) if y]
    return sum(F(z[i])*F(P[i][j])*F(z[j]) for i in nz for j in nz)

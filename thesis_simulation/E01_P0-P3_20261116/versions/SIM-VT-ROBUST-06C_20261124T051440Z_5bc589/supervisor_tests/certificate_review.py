"""Offline review of STOP proof evidence. No state writer, clock driver or transport."""
import math
import re

IDENTITIES = ("model","scene","local_domain","equilibrium","path","controller","initial_state")

def finite(x):
    return type(x) in (float,int) and math.isfinite(x)

def bounded(value, bound):
    return finite(value) and finite(bound) and 0 <= value <= bound

def in_domain(image, domain):
    if not isinstance(image,(tuple,list)) or not isinstance(domain,(tuple,list)) or len(image)!=8 or len(domain)!=8:
        return False
    for a,b in zip(image,domain):
        if not isinstance(a,(tuple,list)) or not isinstance(b,(tuple,list)) or len(a)!=2 or len(b)!=2:
            return False
        if not all(finite(x) for x in (*a,*b)) or not b[0]<=a[0]<=a[1]<=b[1]:
            return False
    return True

def branch_keys(nrefs):
    return {(row,inflight) for row in range(nrefs) for inflight in (0,1) if row+inflight<nrefs}

def phase_review(evidence, expected):
    reasons=[]
    ids=evidence.get("identities",{})
    for key in IDENTITIES:
        ref=expected.get(key)
        if not isinstance(ref,str) or not re.fullmatch("[0-9a-f]{64}",ref) or ids.get(key)!=ref:
            reasons.append(key+"_identity")
    # Equilibrium residual is checked component by component, in the axis' own units.
    residual=evidence.get("equilibrium_residual")
    budget=evidence.get("residual_budget")
    if not (isinstance(residual,(tuple,list)) and isinstance(budget,(tuple,list)) and
            len(residual)==len(budget)==8 and all(bounded(x,y) for x,y in zip(residual,budget))):
        reasons.append("equilibrium_residual")
    # An operator norm for a certified nonlinear metric, or a reviewed alternative Lyapunov proof.
    rho=evidence.get("local_contraction_upper")
    if not (finite(rho) and 0<=rho<1 or evidence.get("alternative_stability_proved") is True):
        reasons.append("stability_certificate")
    if type(evidence.get("consecutive_native_edges")) is not int or evidence["consecutive_native_edges"]<2:
        reasons.append("second_native_edge")
    if not in_domain(evidence.get("warmstart_tube"),evidence.get("warmstart_domain")):
        reasons.append("warmstart_outside_or_unknown")
    if not bounded(evidence.get("storage_upper_J"), evidence.get("certified_storage_cap_J")):
        reasons.append("finger_storage")
    defect=evidence.get("cumulative_positive_defect_J"); reserve=evidence.get("available_budget_J")
    if not (bounded(defect,reserve) and defect<reserve):
        reasons.append("defect_budget")
    if not in_domain(evidence.get("reachable_q"),evidence.get("geometry_q")):
        reasons.append("reachable_geometry")
    if evidence.get("terminal_image_inclusion_proved") is not True:
        reasons.append("terminal_invariance")
    if not bounded(evidence.get("settling_upper_sim_s"),evidence.get("hold_end_upper_sim_s")):
        reasons.append("finite_settling_and_hold")
    if evidence.get("eight_axis_physical_policy_bound") is not True:
        reasons.append("physical_policy")
    expected_keys = branch_keys(247)
    covered=evidence.get("completed_branches",[])
    actual_keys = set()
    for entry in covered:
        if not (isinstance(entry,(tuple,list)) and len(entry)==2 and all(type(v) is int for v in entry)):
            break
        actual_keys.add(tuple(entry))
    if actual_keys != expected_keys or len(covered)!=len(expected_keys):
        reasons.append("complete_prefixes")
    if not (finite(evidence.get("monotonic_deadline_s")) and evidence["monotonic_deadline_s"]>0 and
            evidence.get("termination_bound_verified") is True):
        reasons.append("wall_deadline")
    return dict(findings=reasons,result="BLOCKED" if reasons else "READY_FOR_SEPARATE_REVIEW",
                execution_authorized=False,issued_steps=0)

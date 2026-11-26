"""Finite, scalar all-window refinement of the existing A--B motion line, geometry only."""
from near_search_b import *
cfg=read(ROOT/"configs/strict_window_line_refinement.json")
final=read(ROOT/"geometry/finalists.json")
best=next(x for x in final["candidates"] if x["role"]=="strict_final_step_best")
bq=np.array(best["q_rad"])
tested=[]
def at(t):
    q=qa+t*(bq-qa);val=physical(q);ws=compare_over_stable(q);ok=ws["strict_similarity_all"] and contactclear(val)
    tested.append(dict(alpha=t,all_pass=ok,failed_frames=ws["strict_failed_frames"],B_min_fov=ws["B_min_fov"],B_final=val["fov_ratio"]));return ok
grid=np.linspace(0,1,33)
for t in grid: at(float(t))
passing=[r for r in tested if r["all_pass"]]
low=max(passing,key=lambda r:(r["B_min_fov"],r["alpha"]))["alpha"]
later=[r["alpha"] for r in tested if r["alpha"]>low and not r["all_pass"]]
if later:
    high=min(later)
    for _ in range(20):
        mid=(high+low)/2
        if at(mid):low=mid
        else:high=mid
alpha=max(0.,low-1e-5);assert at(alpha);q=qa+alpha*(bq-qa)
b=physical(q);c=g.match(a,b);ws=compare_over_stable(q);key="B-strict-fullwindow-line"
out=dict(candidate_id=key,role="supplemental_all_window_branch_best",A_id=a_info["candidate_id"],A_q_rad=qa.tolist(),B_q_rad=q.tolist(),q_rad=q.tolist(),A=a,B=b,match=c,stable=ws,alpha=alpha,terminal_reference=best["candidate_id"],search_evaluations=len(tested),refinement_scope="highest measured feasible minimum FOV on finite local line with numerical inward margin",native="pending",model_sha256=g.VISION["model_sha256"],**ws_source())
assert out["stable"]["strict_similarity_all"] and contactclear(b)
write_csv(ROOT/"geometry/strict_window_line_search.csv",tested);save(ROOT/"geometry/refinement.json",out)
print(alpha,b["fov_ratio"],ws["B_min_fov"],ws["strict_failed_frames"],flush=True)

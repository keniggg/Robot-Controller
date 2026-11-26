"""Continuous working-range/axial matching and fixed optical pair validation."""
import itertools
from collections import Counter
import geometric_pair as g
from geometric_pair import np, math, brentq, Rotation

cfg=g.json.loads((g.ROOT/"configs/geometric_extended_search.json").read_text())
lengths=cfg["radii_m"];elevations=cfg["elevation_deg"]
def radial(a,total_degrees):
    rng=a["range_m"];z=a["axial_m"];theta=math.acos(np.clip(z/rng,-1,1));c=math.cos(theta-math.radians(total_degrees))
    return max(rng-.002999,(z-.002999)/c),min(rng+.002999,(z+.002999)/c),z/c

def getangles(a):
    # With u=0, changing center ray and camera pitch changes the target polar angle by their sum.
    lower,upper,optimal=radial(a,1.996)
    if lower<=upper:return 1.996
    return brentq(lambda val:radial(a,val)[1]-radial(a,val)[0],0,1.996)-1e-9
def candidate_geometry():
    counter=Counter();ideal=[]; finalists=[];near=None
    long=g.d.geom_xmat[g.pr.geom].reshape(3,3)[:,0].copy()
    p0,r0=g.pose(g.q0);pa,ra=g.pose(g.qlate)
    for dist,el,az,flip in itertools.product(lengths,elevations,np.arange(0,360,15),[1,-1]):
        phi,theta=np.radians([az,el]);dr=np.array([math.cos(phi)*math.cos(theta),math.sin(phi)*math.cos(theta),math.sin(theta)])
        p=g.tar+dist*dr;v=-dr
        u=long-v*(v@long)
        if np.linalg.norm(u)<.25:counter["degenerate_roll_axis"]+=1;continue
        u=flip*g.unit(u);base=np.column_stack([u,np.cross(v,u),v])
        # Angle fit never reads an image. Obtain each predefined A crop with exact original projection.
        for goal in cfg["A_fov"]:
            try:
                t=g.known(p,base,goal)
            except (ValueError,TypeError):
                counter["invalid_projection"]+=1;continue
            r=base@g.turn(t);a=g.observation(p,r)
            factor=getangles(a); passed=None; tested=[]
            for frac in [1.,.95,.85]:
                total=factor*frac;lo,hi,rc=radial(a,total)
                if hi<lo-1e-11:continue
                for view in [max(0,total-.998),total*.5,min(total,.998)]:
                    key=(round(total,8),round(view,8))
                    if key in tested:continue
                    tested.append(key)
                    rot=total-view
                    rr=np.clip(rc,lo,hi)
                    for rng in sorted(set([rr,(lo+hi)/2,hi,lo]),key=lambda x:abs(x-rc)):
                        pp,rb=g.adjustable(a,view,rot,rng-dist)
                        b=g.observation(pp,rb)
                        check=g.match(a,b);counter["tested_optical_pairs"]+=1
                        if check["geometric_pass"]:
                            passed=dict(p=p,r=r,pp=pp,rr=rb,grid=[dist,int(el),int(az),flip,goal],A=a,B=b,check=check)
                            break
                        if all(v for k,v in check.get("checks",{}).items() if k!="B") and (not near or b["fov_ratio"]>near["B"]["fov_ratio"]):
                            near=dict(grid=[dist,int(el),int(az),flip,goal],A=a,B=b,check=check)
                    if passed:break
                if passed:break
                # Lower angle yields less vertical travel. Test all only for close cases.
                if b["fov_ratio"]<.84:break
            if passed:
                passed["cost"]=min(np.linalg.norm(p-pp)*4+np.linalg.norm(Rotation.from_dcm(rr.T@r).as_rotvec()) for pp,rr in [(p0,r0),(pa,ra)])
                ideal.append(passed);counter["passed_grid_A"]+=1
            counter["evaluated_A"]+=1
    ideal.sort(key=lambda x:x["cost"])
    if near:g.dump(g.ROOT/"results/geometric_nearest_unmatched.json",near)
    return ideal,dict(counter)
def main():
    candidates,counts=candidate_geometry()
    print("ideal",len(candidates),counts,flush=True)
    attempts=[];selected=None
    if candidates:
        k=candidates[0]
        g.dump(g.ROOT/"results/geometric_ideal_best.json",dict(grid=k["grid"],A=k["A"],B=k["B"],match=k["check"]))
    for k in candidates[:96]:
        starts=sorted([g.q0,g.qlate],key=lambda q:np.linalg.norm(g.pose(q)[0]-k["p"])*4+np.linalg.norm(Rotation.from_dcm(g.pose(q)[1].T@k["r"]).as_rotvec()))
        best=None
        for seed in starts:
            q,err,deg=g.run_ik(k["p"],k["r"],seed)
            if not best or err+deg*.01<best[1]+best[2]*.01:best=(q,err,deg)
            if err<1e-5 and deg<.005:break
        qa,err,deg=best
        item=dict(grid=k["grid"],ik_A_residual_m=err,ik_A_residual_deg=deg,qA=qa.tolist());attempts.append(item)
        if err>1e-5 or deg>.005:continue
        qb,eb,db=g.run_ik(k["pp"],k["rr"],qa)
        A=g.physical(qa);B=g.physical(qb);check=g.match(A,B)
        item.update(ik_B_residual_m=eb,ik_B_residual_deg=db,checks=check["checks"])
        if not check["geometric_pass"]:continue
        bad=[p for x in [A,B] for p in x["static_geom_contacts"] if set(p[:2])!={"target_obb","carton_work_support_geom"}]
        item["unexpected_static_contacts"]=bad
        if bad:continue
        selected=dict(grid=k["grid"],A=A,B=B,match=check,geometry_only=True,native_admission="PENDING")
        g.dump(g.ROOT/"plans/geometric_selected_pair.json",selected)
        break
    g.dump(g.ROOT/"results/geometric_refined_ik.json",attempts)
    counts.update(ik_A_attempts=len(attempts),zero_step_static_pair=int(bool(selected)),model_sha256=g.VISION["model_sha256"],mj_step=0,render=0,inference=0)
    g.dump(g.ROOT/"results/geometric_refined_summary.json",counts);print(counts,flush=True)
if __name__=="__main__":main()

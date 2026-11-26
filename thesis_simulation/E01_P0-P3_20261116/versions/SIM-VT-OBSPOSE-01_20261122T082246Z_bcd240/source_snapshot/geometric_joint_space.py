"""Search actual named-joint FK configurations, using no images or detection feedback."""
from geometric_pair import *
from collections import Counter
from heapq import nsmallest

cfg=json.loads((ROOT/"configs/geometric_joint_space_search.json").read_text())
gen=np.random.RandomState(cfg["seed"])
counts=Counter()
closest=None
full_result=None
interval_m=.002999
contact_allow={"target_obb","carton_work_support_geom"}

def actual_candidates():
    qold=[q0,qlate]+[np.array(x["qA"]) for x in json.loads((ROOT/"results/geometric_refined_ik.json").read_text())]
    heap=[]
    for i in range(cfg["max_draws"]):
        if i<16384:q=gen.uniform(qlo,qhi)
        else:
            q=qold[gen.randint(len(qold))]+gen.normal(0.,[.20,.45,.85][i%3],6)
            q=np.clip(q,qlo,qhi)
        p,r=pose(q);v=tar-p;xyz=v@r;rng=np.linalg.norm(v)
        if not (.005<p[2]-tar[2] and .14<rng<.65 and xyz[2]>.09):continue
        x,y=xyz[:2]/xyz[2]
        if abs(x)>.78 or not .16<y<1.22:continue
        rr=(vertices-p)@r
        if min(rr[:,2])<=pr.depth_range[0]:continue
        cr=rr[:,:2]/rr[:,2:]*[fx,fy]+[cx,cy]
        wh=cr.max(0)-cr.min(0)
        # Predicted pixel shift from both viewing-angle caps and axial/range limits.
        theta=np.arccos(np.clip(xyz[2]/rng,-1,1));zb=min(1.,(xyz[2]+.003)/(rng-.003))
        angular_budget=min(np.radians(2.),theta-np.arccos(zb))
        if angular_budget<=0:continue
        vertical_gain=angular_budget*fy*(1+y*y)
        predicted_required_fraction=(.90-.239)*wh[1]/max(1.,vertical_gain)
        rank=predicted_required_fraction+.12*abs(y-.62)+.02*abs(x)
        heap.append((float(rank),i,q))
    counts["optical_prefilter_pass"]=len(heap)
    return nsmallest(cfg["max_root_seed"],heap)

def ideal_B(a):
    for frac in [1.,.94,.84]:
        high=1.996*frac
        for ratio in [.5,.25,.75,0.,1.]:
            def angles(total):
                floor=max(0.,total-.998);ceil=min(total,.998)
                return floor+(ceil-floor)*ratio,total-floor-(ceil-floor)*ratio
            def radial(total):
                view,rot=angles(total)
                p,r=adjustable(a,view,rot,0.)
                cosine=unit(tar-p)@r[:,2]
                lo=max(a["range_m"]-interval_m,(a["axial_m"]-interval_m)/cosine)
                hi=min(a["range_m"]+interval_m,(a["axial_m"]+interval_m)/cosine)
                pref=a["axial_m"]/cosine
                return lo,hi,pref
            lo,hi,pref=radial(high)
            if hi<lo:
                total=brentq(lambda h:radial(h)[1]-radial(h)[0],0.,high)-1e-9
                lo,hi,pref=radial(total)
            else:total=high
            view,rot=angles(total)
            for rng in set([np.clip(pref,lo,hi),(lo+hi)/2,hi,lo]):
                p,r=adjustable(a,view,rot,rng-a["range_m"])
                b=observation(p,r)
                if not b:continue
                c=match(a,b)
                yield p,r,b,c
            # At equal split/full angular motion capture near misses quickly.
            if ratio==.5 and frac==1. and b and b["fov_ratio"]<.82:return

def main():
    global closest
    seeds=actual_candidates()
    print("FK prefilter and roots",counts,len(seeds),flush=True)
    attempts=[];complete=False;seen=set()
    for rank,index,q in seeds:
        counts["root_seeds"]+=1
        def aa(j,x):
            qq=q.copy();qq[j]=x
            pp,rr=pose(qq);return observation(pp,rr)
        for j in [4,5,3]:
            vals=np.unique(np.clip(q[j]+np.array([-.48,-.24,-.1,0.,.1,.24,.48]),qlo[j],qhi[j]))
            obs=[aa(j,x) for x in vals]
            for target in [.221,.239]:
                root=None
                for k in sorted(range(len(vals)-1),key=lambda k:abs((vals[k]+vals[k+1])/2-q[j])):
                    if not (obs[k] and obs[k+1]):continue
                    f0,f1=[o["fov_ratio"]-target for o in obs[k:k+2]]
                    if f0*f1>0:continue
                    try:
                        root=brentq(lambda x:aa(j,x)["fov_ratio"]-target,vals[k],vals[k+1],xtol=1e-10)
                    except (ValueError,TypeError):continue
                    break
                if root is None:continue
                qa=q.copy();qa[j]=root;key=tuple(np.round(qa,7))
                if key in seen:continue
                seen.add(key);counts["solved_A"]+=1
                a=physical(qa)
                if not a:continue
                box=a["box_uvuv"]
                if not (box[0]>=-.5 and box[1]>=-.5 and box[2]<=w-.5 and box[3]>h-.5):continue
                counts["bottom_only_A"]+=1
                if any(set(pair[:2])!=contact_allow for pair in a["static_geom_contacts"]):
                    counts["A_static_contact_rejection"]+=1
                    continue
                counts["static_clear_A"]+=1
                for p,r,b,c in ideal_B(a):
                    counts["B_optical_evaluations"]+=1
                    if not all(x for k,x in c["checks"].items() if k!="B"):continue
                    better=closest is None or b["fov_ratio"]>closest["ideal_B"]["fov_ratio"]
                    if better:closest=dict(A=a,ideal_B=b,match=c,grid_index=index)
                    if not c["geometric_pass"]:continue
                    qb,e,t=run_ik(p,r,qa);bs=physical(qb);fc=match(a,bs)
                    counts["B_nearby_IK"]+=1
                    if not bs:continue
                    bad=[x for x in bs["static_geom_contacts"] if set(x[:2])!=contact_allow]
                    attempts.append(dict(index=index,A_q=qa.tolist(),B_q=qb.tolist(),B_IK_residual_m=e,B_IK_residual_deg=t,
                                         FK_checks=fc["checks"],unexpected_B=bad))
                    if not fc["geometric_pass"] or bad:continue
                    pair=dict(A=a,B=bs,match=fc,geometry_only=True,native_admission="PENDING",selection="first matched joint-space pair",seed_rank=rank,index=index)
                    dump(ROOT/"plans/geometric_selected_pair.json",pair)
                    complete=True;break
                if complete or counts["solved_A"]>=3500:break
            if complete or counts["solved_A"]>=3500:break
        if complete or counts["solved_A"]>=3500:break
    if closest:
        a,b=closest["A"],closest["ideal_B"]
        q,e,t=run_ik(np.array(b["camera_world_m"]),np.array(b["rotation_world_from_optical_cv"]),np.array(a["q_rad"]))
        fb=physical(q);closest.update(closest_actual_FK_B=fb,actual_FK_match=match(a,fb),ik_residual_m=e,ik_residual_deg=t)
        dump(ROOT/"results/geometric_joint_nearest.json",closest)
    dump(ROOT/"results/geometric_joint_ik.json",attempts)
    counts.update(max_draws=cfg["max_draws"],matched=int(complete))
    dump(ROOT/"results/geometric_joint_summary.json",dict(counts))
    print(dict(counts),flush=True)
if __name__=="__main__":main()

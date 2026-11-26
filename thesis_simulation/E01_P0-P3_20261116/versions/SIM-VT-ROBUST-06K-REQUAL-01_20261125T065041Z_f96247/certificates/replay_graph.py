"""Finite offline replay of all 110,656 (q,v,warm) vertices and STOP timings."""
import argparse,csv,hashlib,importlib.util,json
from pathlib import Path
import numpy as np
S=Path(__file__).resolve().parent/"inputs"
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def put(p,v):p.write_text(json.dumps(v,indent=2,allow_nan=False)+"\n")
def rows(p):return list(csv.DictReader(p.open(encoding="utf-8-sig")))
def write(p,v):
    with p.open("w",newline="")as f:w=csv.DictWriter(f,fieldnames=v[0].keys());w.writeheader();w.writerows(v)
def signed_form(zlo,zhi,P):
    lo=np.zeros(zlo.shape[:-1]);hi=lo.copy()
    for i in range(24):
        for j in range(i+1):
            c=P[i,j]*(1 if i==j else 2)
            if c==0:continue
            vals=[zlo[...,i]*zlo[...,j],zlo[...,i]*zhi[...,j],zhi[...,i]*zlo[...,j],zhi[...,i]*zhi[...,j]]
            l=np.nextafter(np.minimum.reduce(vals),-np.inf);u=np.nextafter(np.maximum.reduce(vals),np.inf)
            if c<0:u,l=l,u
            lo=np.nextafter(lo+np.nextafter(c*l,-np.inf),-np.inf)
            hi=np.nextafter(hi+np.nextafter(c*u,np.inf),np.inf)
    return lo,hi
def main(out):
    out.mkdir(parents=True,exist_ok=False)
    source=S/"graph.npz";g=np.load(source,allow_pickle=False);shape=np.load(S/"E/terminal_candidates/shapes.npz",allow_pickle=False)
    x=g["x"];box=g["box"];refs=g["references"];center=np.tile(shape["center"],(247,1));center[:,0]=refs[:,0]
    csvref=np.array([[float(r[n]) for n in ["q1_rad","q2_rad","q3_rad","q4_rad","q5_rad","q6_rad","left_m","right_m"]] for r in rows(S/"02/validators/basis/reference.csv")])
    assert np.array_equal(csvref.view("u8"),refs.view("u8")) and np.array_equal(refs,np.load(S/"E/bench_single_axis/bench_path.npz")["ref"])
    assert np.all(refs[:,1:]==refs[0,1:]) and np.array_equal(refs[0,-2:],[-.02499,.02499])
    assert np.all(shape["D"]>0) and np.all(shape["A_P"].T==shape["A_P"]);dif=x-center[:,None]
    low=np.nextafter(np.nextafter(dif,-np.inf)/shape["D"],-np.inf);hi=np.nextafter(np.nextafter(dif,np.inf)/shape["D"],np.inf)
    bounds=[signed_form(a,b,shape["A_P"]) for a,b in zip(np.array_split(low,8),np.array_split(hi,8))]
    l,u=(np.concatenate(values,axis=0) for values in zip(*bounds))
    assert np.array_equal(l.view("u8"),g["membership_squared_lo"].view("u8")) and np.array_equal(u.view("u8"),g["membership_squared_hi"].view("u8"))
    assert np.all((u<=1/1024.) | (l>1/1024.))
    member=u<=1/1024.;good=np.maximum(0.,l)
    with (out/"graph_nonnegative.npz").open("xb") as f:np.savez_compressed(f,x=x,box=box,references=refs,membership_squared_lo=good,membership_squared_hi=u)
    policy=json.loads((S/"D/settling_criteria/policy.json").read_text())
    crit=S/"02/validators/basis/boundary_criteria.py"
    spec=importlib.util.spec_from_file_location("criteria",crit);mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    bound=mod.Bounds(x,box,policy); domain=json.loads((S/"C/geometry_binding/local_safe_domain.json").read_text());dt=policy["dt_ns"];nh=policy["additional_hold_ns"]//dt
    assert (bound.lo>=domain["lower"]).all() and (bound.hi<=domain["upper"]).all()
    audit=rows(S/"E/prefix_final_audit/owner_events.csv");original=rows(S/"F/prefix_rebinding/986_inflight.csv")
    cache={};cases=[];branches=[];prefixes=[]
    for k in range(247):
        rr=[]
        for j in range(k,min(k+1,246)+1):
            case_rows=[]
            for off in (0,1):
                sig=(j,off)
                if sig not in cache:
                    arm=bound.dwell(j,off,True);finger=bound.dwell(j,off,False);assert arm is not None and finger is not None
                    h=max(arm,finger)+1;assert bound.hold(j,h,h+nh)
                    entry=off+int(np.flatnonzero(member[j,off:])[0])
                    ends=None
                    for a in range(h,x.shape[1]-nh):
                        b=a+nh
                        if not member[j,a:b+1].all() or not bound.hold(j,a,b):continue
                        drift=np.nextafter(np.maximum(abs(bound.lo[j,h-1:b+1]-bound.hi[j,h-1]),abs(bound.hi[j,h-1:b+1]-bound.lo[j,h-1])),np.inf)
                        if (drift.max(axis=0)<=policy["maximum_drift_by_axis"]).all() and bound.quiet_arm[j,h:b].all() and bound.quiet_finger[j,h:b].all():
                            ends=b;break
                    assert ends is not None
                    cache[sig]=dict(arm_dwell=arm,finger_dwell=finger,entry=entry,hold_start=h,original_end=h+nh,
                                   qualified_hold_start=ends-nh,terminal_end=ends,entry_ns=(entry-off)*dt,hold_end_ns=(ends-off)*dt,
                                   terminal_drift_by_axis=bound.span(j,ends-nh,ends).tolist())
                raw=audit[len(cases)];previous=original[len(cases)]
                assert (int(raw["prefix"]),int(raw["branch_index"]),int(raw["last_reference_row"]),int(raw["freeze_offset"]))==(k,len(branches),j,off)
                assert raw["latched"]==raw["fenced"]=="True"
                z=cache[sig]
                assert abs(z["entry_ns"]*1e-9-float(previous["first_entry_s"]))<1e-12 and abs(z["hold_end_ns"]*1e-9-float(previous["finite_end_s"]))<1e-12
                row=dict(prefix=k,branch=len(branches),last_reference_row=j,offset=off,ref_sha256=hashlib.sha256(refs[j].tobytes()).hexdigest(),**z)
                cases.append(row);case_rows.append(row)
            br=dict(prefix=k,branch=len(branches),last_reference_row=j,offsets=[0,1],latest_entry_ns=max(r["entry_ns"] for r in case_rows),latest_hold_end_ns=max(r["hold_end_ns"] for r in case_rows))
            branches.append(br);rr.append(br)
        prefixes.append(dict(prefix=k,branches=[r["branch"] for r in rr],latest_entry_ns=max(r["latest_entry_ns"] for r in rr),latest_hold_end_ns=max(r["latest_hold_end_ns"] for r in rr)))
    assert (len(prefixes),len(branches),len(cases))==(247,493,986)
    for n,tab in (("247_prefix",prefixes),("493_timing",branches),("986_inflight",cases)):write(out/(n+".csv"),tab)
    put(out/"numeric_receipt.json",dict(vertices=247*448,signed_norm_bounds_bit_equal=True,
       raw_negative_lower_cells=int((l<0).sum()),raw_min=float(l.min()),membership_changed_by_psd_intersection=int(np.sum(member!=(u<=1/1024))),
       justification="Nonnegative exact quadratic form proven by 24x24 positive-definite directed LDL; intersection raises only negative lower endpoints.",
       counts=[len(prefixes),len(branches),len(cases)],delivered_reference_sha256=sha(S/"02/validators/basis/reference.csv"),
       unique_frozen_graph_timing_pairs=len(cache),inside_at_freeze=sum(member[:,0]).item(),
       last_entry_ns=max(r["entry_ns"] for r in cases),last_hold_end_ns=max(r["hold_end_ns"] for r in cases),
       highest_drift_by_axis=np.max([r["terminal_drift_by_axis"] for r in cases],axis=0).tolist(),dt_ns=dt,
       shape=list(x.shape),unresolved_memberships=0,domain_contains_all_enclosures=True,
       interpretation="Detached mathematics on sealed compiled-state graph. New-model qualification requires further operator, state and geometry equivalence.",integrations=0))
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--out",type=Path,required=True);main(p.parse_args().out)

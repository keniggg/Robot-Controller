"""Certify 85 pairs on the full 8-D box using the fresh compiled readback only.
No model loader. Frozen separating directions select a projection, never a distance.
"""
import argparse,csv,hashlib,itertools,json
from fractions import Fraction
from pathlib import Path
import mpmath as mp
import numpy as np

BASE=Path(__file__).resolve().parent
iv=mp.iv
iv.dps=50
def read(p):return json.loads(p.read_bytes())
def rows(p):return list(csv.DictReader(p.open(encoding="utf-8-sig")))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def vec(v):return iv.matrix([iv.mpf(float(x)) for x in v])
def skew(v):
    x,y,z=v
    return iv.matrix([[0,-z,y],[z,0,-x],[-y,x,0]])
def rot(quat):
    q=vec(quat);q=q/iv.sqrt(sum(v*v for v in q));w,x,y,z=q
    K=skew([x,y,z]);return iv.eye(3)+2*w*K+2*K*K
def bounds(v):
    return np.nextafter(float(v.a),-np.inf),np.nextafter(float(v.b),np.inf)
def midpoint(a):
    return np.array([[float(a[i,j].mid) for j in range(a.cols)] for i in range(a.rows)])
def dyadic(x):return Fraction.from_float(float(x))
def l1(vec):return sum(abs(dyadic(z)) for z in vec)
def support(vertices,R,T,n):
    nn=vec(n);lo,hi=bounds(sum(nn[a]*T[a] for a in range(3)))
    for k in range(3):
        ka,kb=bounds(sum(nn[a]*R[a,k] for a in range(3)))
        x=vertices[:,k];a=x*ka;b=x*kb
        lo=np.nextafter(lo+np.nextafter(np.minimum(a,b),-np.inf),-np.inf)
        hi=np.nextafter(hi+np.nextafter(np.maximum(a,b),np.inf),np.inf)
    return float(np.min(lo)),float(np.max(hi))
def main(primary,out):
    out.mkdir(parents=True,exist_ok=False)
    raw=read(primary/'raw_model.json');cfg=read(primary/'compiled_fields.json')
    state=read(primary/'native_runtime.json');fcl=rows(primary/'fcl_native.csv')
    dom=read(BASE/'inputs/C/geometry_binding/local_safe_domain.json')
    old=rows(BASE/'inputs/C/geometry_binding/pair_interval_separators.csv')
    roster=rows(BASE/'inputs/P/geometry/pair_roster.csv')
    lo,hi,q=[np.array(dom[k]) for k in ('lower','upper','center')]
    assert np.array_equal(q.view('u8'),np.asarray(state['actual_qpos']).view('u8'))
    joints=cfg['joints'];m=raw
    assert all(np.asarray(raw['jnt_pos']).ravel()==0) and len(joints)==8
    bybody=[[i for i,b in enumerate(raw['jnt_bodyid']) if b==bid] for bid in range(raw['nbody'])]
    R=[iv.eye(3)];T=[vec([0.,0.,0.])]
    for b in range(1,m['nbody']):
        p=m['body_parentid'][b];rb=R[p]*rot(m['body_quat'][b]);tb=T[p]+R[p]*vec(m['body_pos'][b])
        for j in bybody[b]:
            adr=joints[j]['qpos_address'];assert adr==j
            x=iv.mpf(float(q[j]))-iv.mpf(float(m['qpos0'][j]));ax=m['jnt_axis'][j]
            assert list(ax).count(0)==2 and max(abs(v) for v in ax)==1
            if joints[j]['type']==2:tb+=rb*vec(ax)*x
            else:
                assert joints[j]['type']==3
                K=skew(vec(ax));rb=rb*(iv.eye(3)+iv.sin(x)*K+(1-iv.cos(x))*K*K)
        R.append(rb);T.append(tb)
    geo=[];ids=[];deltaR=[];deltaT=[];mesh_ids={}
    for gid,g in enumerate(cfg['geometries']):
        if not (g['contype'] or g['conaffinity']):continue
        ids.append(gid);b=g['body'];rg=R[b]*rot(g['quat']);tg=T[b]+R[b]*vec(g['pos_m']);link={}
        deltaR.append(float(np.max(abs(midpoint(rg)-np.array(m['eval']['geom_xmat'][gid]).reshape(3,3)))))
        deltaT.append(float(np.max(abs(midpoint(tg).flatten()-np.array(m['eval']['geom_xpos'][gid])))))
        if g['type']==7:
            mesh=cfg['meshes'][g['resource']]; name=mesh['name'];vp=primary/('mesh_v_'+name+'.bin');fp=primary/('mesh_f_'+name+'.bin')
            v=np.fromfile(vp,dtype='<f4').astype('<f8').reshape(-1,3);tri=np.fromfile(fp,dtype='<i4').reshape(-1,3)
            assert len(v)==mesh['vertices'] and len(tri)==mesh['faces'] and tri.min()>=0 and tri.max()<len(v)
            mesh_ids[name]=dict(vertices=sha(vp),faces=sha(fp))
            va=np.abs(v);r=dyadic(np.nextafter(np.nextafter(va[:,0]+va[:,1],np.inf)+va[:,2],np.inf).max())+l1(g['pos_m'])
            while b:
                for j in reversed(bybody[b]):
                    dq=max(abs(dyadic(lo[j])-dyadic(q[j])),abs(dyadic(hi[j])-dyadic(q[j])))
                    if joints[j]['type']==2:
                        link[j]=dq;r+=max(abs(dyadic(lo[j])-dyadic(m['qpos0'][j])),abs(dyadic(hi[j])-dyadic(m['qpos0'][j])))
                    else:link[j]=r*dq
                r+=l1(m['body_pos'][b]);b=m['body_parentid'][b]
        else:
            assert g['type']==6
            name=g['name'];v=np.array(list(itertools.product(*[(-s,s) for s in g['size_m']])))
            while b:
                assert not bybody[b],'moving box must receive a displacement bound'
                b=m['body_parentid'][b]
        geo.append((name,v,rg,tg,link))
    assert max(deltaR+deltaT)<1e-12 and len(geo)==17 and len(roster)==136
    proof=[];domain_pairs=[r for r in roster if r['relation']=='must_check']
    assert len(old)==len(domain_pairs)==len(fcl)==85
    for r,prev,fc in zip(domain_pairs,old,fcl):
        i,j=[int(r[k]) for k in ('i','j')];ga,gb=geo[i],geo[j]
        assert (r['a'],r['b'])==(prev['geom_i'],prev['geom_j'])==(ga[0],gb[0])
        assert (int(fc['i']),int(fc['j']),int(fc['collision']))==(i,j,0)
        n=json.loads(prev['normal_json']);assert sum(dyadic(d)**2 for d in n)<=1
        au=support(*ga[1:4],n)[1];bl=support(*gb[1:4],n)[0]
        a,b=ga[4],gb[4];motion=sum(a[k] for k in a.keys()-b.keys())+sum(b[k] for k in b.keys()-a.keys())
        lower=float(np.nextafter(float(dyadic(bl)-dyadic(au)-motion),-np.inf))
        assert lower>0 and lower<=float(fc['clearance_m'])
        proof.append(dict(i=i,j=j,a=r['a'],b=r['b'],lower_m=lower,native_center_distance_m=float(fc['clearance_m']),a_projection_upper_m=au,b_projection_lower_m=bl,displacement_upper_m=float(np.nextafter(float(motion),np.inf)),historical_lower_m=float(prev['continuous_distance_lower_m']),normal=n))
    result=dict(lower=lo.tolist(),upper=hi.tolist(),center=q.tolist(),pair_lower_m=proof,unresolved=0,
      minimum_m=min(p['lower_m'] for p in proof),historical_lower_values_equal=sum(p['lower_m']==p['historical_lower_m'] for p in proof),
      matrices_checked=len(ids),max_fk_matrix_abs=max(deltaR),max_fk_position_abs_m=max(deltaT),
      source_sha256={p.name:sha(p) for p in (primary/'compiled_fields.json',primary/'raw_model.json',primary/'fcl_native.csv',BASE/'inputs/P/geometry/pair_roster.csv',BASE/'inputs/C/geometry_binding/pair_interval_separators.csv')},meshes=mesh_ids,
      scope="continuous entire closed Q8 product, archived separating normals, freshly exported native compiled vertices and poses",new_mjb_sha256=sha(BASE.parent/'model/new_stop_bench.mjb'))
    (out/'local_geometry.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--primary',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    a=p.parse_args();main(a.primary,a.out)

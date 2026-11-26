"""Certify that a physical carton vertex stays strictly inside the camera frustum over the signed six-axis box."""
import itertools,numpy as np
from scene import D,setup,get,jsonread,csvwrite,dump,sha
def main():
    m,d,pr,_=setup();a=jsonread(D/'candidate_poses/shortlist.json')
    qsets={'ORIGINAL_A':a['original_A']['q_rad'],'ORIGINAL_B':a['original_B']['q_rad'],**{v['name']:v['q_rad'] for v in a['candidates']}}
    v=np.load(D/'error_sets/sets.npz');lo,hi=v['lo'],v['hi']
    # Camera rigid-motion bound from original kinematic subtree, including the camera local offset.
    radii=[];camera_body=m.cam_bodyid[pr.camera]
    for j in range(6):
        k=camera_body;to=m.jnt_bodyid[m.joint('Joint%d'%(j+1)).id];dist=np.linalg.norm(m.cam_pos[pr.camera])
        while k!=to:
            assert k>0
            dist+=np.linalg.norm(m.body_pos[k]);k=m.body_parentid[k]
        assert np.linalg.norm(m.jnt_pos[m.joint('Joint%d'%(j+1)).id])<1e-10
        radii.append(float(dist))
    fx,fy,cx,cy,w,h=pr.k
    # Linear inequalities in CV optical XYZ, units metres after row normalization.
    N=np.array([[fx,0,cx+.5],[-fx,0,w-.5-cx],[0,fy,cy+.5],[0,-fy,h-.5-cy],[0,0,1],[0,0,-1]],float)
    add=np.array([0,0,0,0,-pr.depth_range[0],pr.depth_range[1]])
    lengths=np.linalg.norm(N,axis=1)
    out=[];summ=[]
    for name,q in qsets.items():
        stack=[(lo,hi,0)];positive=0;unknown=0;lb=[];visited=0
        while stack:
            lower,upper,depth=stack.pop()
            mid=(lower+upper)/2;hw=(upper-lower)/2;get(m,d,pr,np.asarray(q)+mid);visited+=1
            # Physical box of target_obb: geometric support belongs to the original collision body.
            geom=m.geom('target_obb').id;world=(np.array(list(itertools.product([-1,1],repeat=3)))*m.geom_size[geom])@d.geom_xmat[geom].reshape(3,3).T+d.geom_xpos[geom]
            cv=(world-d.cam_xpos[pr.camera])@d.cam_xmat[pr.camera].reshape(3,3)*[1,-1,-1]
            centre_radius=np.linalg.norm(cv,axis=1)
            # Norm of attitude difference <= sum of absolute joint deviations in radians.
            bound=np.dot(radii,hw)+centre_radius*np.sum(hw)
            cert=((cv@N.T+add)/lengths).min(axis=1)-bound-1e-8
            pi=int(cert.argmax());clear=float(cert[pi]);ok=clear>0
            out.append([name,visited,depth,pi,clear,ok,*lower,*upper])
            if ok:positive+=1;lb.append(clear)
            elif depth<14:
                j=int(np.argmax((upper-lower)*(np.array(radii)+max(centre_radius))));left=upper.copy();right=lower.copy();left[j]=right[j]=mid[j]
                stack.extend([(lower,left,depth+1),(right,upper,depth+1)])
            else:unknown+=1
        summ.append(dict(pose=name,positive_cover=bool(not unknown and positive),positive_leaves=positive,unresolved_leaves=unknown,queries=visited,weakest_certified_vertex_frustum_margin_m=min(lb) if lb else None))
    csvwrite(D/'geometry/frustum_box_cells.csv',['pose','node','depth','physical_box_vertex','certified_margin_m','positive']+['loJ%d'%i for i in range(1,7)]+['hiJ%d'%i for i in range(1,7)],out)
    dump(D/'geometry/frustum_box.json',dict(radii_m=radii,shape='physical collision box vertices',semantics='strictly positive-area intersection with the image frustum for a full-dimensional carton, incl. depth clips; no occlusion modelling or detector inference; not an area fraction certificate',results=summ))
    print(summ)
if __name__=='__main__':main()

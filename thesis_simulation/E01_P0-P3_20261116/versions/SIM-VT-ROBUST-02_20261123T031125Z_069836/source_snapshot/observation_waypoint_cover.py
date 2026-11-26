"""Bound projected visible footprint of the convex carton envelope at the fixed observation waypoint."""
from research_io import D,R,read,write,table
from design_core import Geometry,OLD
from scipy.spatial import ConvexHull
import numpy as np
# The original observation uses the convex 2D outline of all 12 forward vertices.
# For positive camera depths, convex projection commutes with taking this 3D hull.
def clipped(vertices,values):
    p=np.asarray(vertices);v=np.asarray(values)
    if np.all(v>=0):return p
    if np.all(v<0):return np.empty((0,3))
    out=[]
    for i,x in enumerate(p):
        j=(i-1)%len(p)
        if (v[i]>=0)!=(v[j]>=0):out.append(p[j]+(x-p[j])*v[j]/(v[j]-v[i]))
        if v[i]>=0:out.append(x)
    return np.array(out)
def main():
    pose=read(D/'candidate_paths/spatial_legs.json')['candidates']['B'];q=np.array(pose['waypoints_q8'])[:,:6]
    geom=Geometry(read(OLD/'audit/init/independent_camera_settled/observed_start.json'));g=geom.g
    ar=geom.optical(q[0])['full_area_px2'];v=g.vertices;hull=ConvexHull(v)
    faces=v[hull.simplices]; normals=hull.equations[:,:3]; facearea=np.linalg.norm(np.cross(faces[:,1]-faces[:,0],faces[:,2]-faces[:,0]),axis=1)*.5
    rho=np.array(read(R/'geometry/frustum_box.json')['radii_m'])
    with np.load(R/'error_sets/sets.npz') as z:lo=z['lo'];hi=z['hi']
    fx,fy,cx,cy,w,h=g.pr.k
    planes=np.array([[fx,0,cx+.5],[-fx,0,w-.5-cx],[0,fy,cy+.5],[0,-fy,h-.5-cy]])
    planes/=np.linalg.norm(planes,axis=1)[:,None]
    seq=[(lo,hi,0)];data=[];minf=1.;mina=1.;un=0; passed=0
    limit=4096
    while seq:
        a,b,depth=seq.pop();hw=(b-a)*.5;mid=(a+b)*.5
        pos,rot=g.pose(q[1]+mid)
        disp=hw@rho+1e-12
        cv=(faces-pos)@rot
        dpos=np.linalg.norm(faces-pos,axis=2)*hw.sum()+disp
        assert np.min(cv[:,:,2]-dpos)>g.pr.depth_range[0] and np.max(cv[:,:,2]+dpos)<g.pr.depth_range[1]
        dot=np.einsum('ij,ij->i',normals,pos-faces[:,0])
        upper=fx*fy*(facearea*np.maximum(dot+disp,0)/np.prod(cv[:,:,2]-dpos,axis=1)).sum()+1e-6
        lower=fx*fy*(facearea*np.maximum(dot-disp,0)/np.prod(cv[:,:,2]+dpos,axis=1)).sum()-1e-6
        nominal=fx*fy*(facearea*np.maximum(dot,0)/np.prod(cv[:,:,2],axis=1)).sum()
        obs=g.observation(pos,rot)
        assert abs(obs['full_area_px2']-nominal)<1e-5
        kept=0.
        for tri,n,fdiam,support in zip(cv,normals,dpos,dot):
            if support<=disp:continue
            poly=tri.copy();pad=np.max(fdiam)
            for pl in planes:
                poly=clipped(poly,poly@pl-pad) if len(poly)>=3 else np.empty((0,3))
            for i in range(1,len(poly)-1):
                frag=poly[[0,i,i+1]]
                area=.5*np.linalg.norm(np.cross(frag[1]-frag[0],frag[2]-frag[0]))
                kept+=fx*fy*area*(support-disp)/np.prod(frag[:,2]+pad)
        frac=max(0,kept-1e-6)/upper; size=lower/ar
        r=obs['range_m']
        assert frac<=obs['fov_ratio']+1e-8 and size<=obs['full_area_px2']/ar+1e-8
        ok=frac>=.50 and size>=.4 and r-disp>=.08 and r+disp<=.22
        split=not ok and depth<15 and len(data)+len(seq)<limit-2
        data.append([len(data),depth,frac,size,r-disp,r+disp,ok,split,*a,*b])
        if split:
            j=np.argmax(hw*(rho+np.max(np.linalg.norm(cv,axis=2))));u=b.copy();l=a.copy();u[j]=l[j]=mid[j];seq.extend([(a,u,depth+1),(l,b,depth+1)])
        elif ok:
            passed+=1;minf=min(minf,frac);mina=min(mina,size)
        else:un+=1
    table(D/'results/observation_waypoint_cells.csv',['cell','depth','fov_lower','area_relative_to_fixed_nominal_A_lower','range_lower_m','range_upper_m','certified','split']+['lo_J%d'%i for i in range(1,7)]+['hi_J%d'%i for i in range(1,7)],data)
    result=dict(status='PASS_CONTINUOUS_OPTICAL_ENVELOPE' if un==0 else 'PARTIAL_CONTINUOUS_OPTICAL_ENVELOPE',tested_nodes=len(data),certified_leaves=passed,unresolved_leaves=un,full_box_fov_lower=minf if un==0 else None,full_box_relative_area_lower=mina if un==0 else None,nominal_A_reference_area_px2=ar,meaning='3D convex hull of the same 12 frozen projection vertices. Clip each outward triangle against camera frustum halfspaces contracted by translation and rotation bounds, then bound perspective triangle area by fx*fy*area*camera_plane_distance/(z0*z1*z2). Sum positive facing triangles. Range bounded by camera translation. No occlusion or photometric evidence.')
    write(D/'results/observation_waypoint_cover.json',result);print(result)
if __name__=='__main__':main()

"""Exact outline for the frozen box proxy and one single-bone printed face."""
from itertools import product
import xml.etree.ElementTree as ET

def outline(points):
    points = sorted(set(map(tuple, points)))
    def cross(o,a,b):
        return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    def chain(seq):
        part = []
        for p in seq:
            while len(part)>=2 and cross(part[-2],part[-1],p)<=0:
                part.pop()
            part.append(p)
        return part
    return chain(points)[:-1]+chain(reversed(points))[:-1]

def area(poly):
    return abs(sum(a[0]*b[1]-a[1]*b[0] for a,b in zip(poly,poly[1:]+poly[:1])))*.5

def crop(poly,width,height):
    for axis,edge,sign in ((0,-.5,1),(0,width-.5,-1),(1,-.5,1),(1,height-.5,-1)):
        new = []
        for a,b in zip(poly,poly[1:]+poly[:1]):
            ai,bi = (a[axis]-edge)*sign>=0, (b[axis]-edge)*sign>=0
            if ai: new.append(a)
            if ai!=bi:
                t=(edge-a[axis])/(b[axis]-a[axis])
                new.append(tuple(x+t*(y-x) for x,y in zip(a,b)))
        poly = new
    return poly

class Projector:
    def __init__(self,mj,np,model,xml):
        self.np=np
        self.geom=model.geom('carton_side_proxy').id
        self.body=model.body('diagnostic_target').id
        self.camera=model.camera('unknown_rgbd').id
        skin=ET.parse(xml).find(".//skin[@name='carton_top_skin']")
        bone=skin.find('bone')
        assert len(skin.findall('bone'))==1 and bone.attrib==dict(body='diagnostic_target',
            bindpos='0 0 0',bindquat='1 0 0 0',vertid='0 1 2 3',vertweight='1 1 1 1')
        assert model.geom_type[self.geom]==mj.mjtGeom.mjGEOM_BOX
        self.skin=np.fromstring(skin.attrib['vertex'],sep=' ').reshape(4,3)
        self.box=np.array(list(product((-1.,1.),repeat=3)))*model.geom_size[self.geom]
        self.depth_range=model.vis.map.znear*model.stat.extent,model.vis.map.zfar*model.stat.extent
        width,height=map(int,model.cam_resolution[self.camera])
        sw,sh=model.cam_sensorsize[self.camera]
        fx,fy,ox,oy=model.cam_intrinsic[self.camera]
        self.k=float(fx*width/sw),float(fy*height/sh),float((width-1)/2-ox*width/sw),float((height-1)/2+oy*height/sh),width,height

    def sample(self,d):
        np=self.np
        g,b,c=self.geom,self.body,self.camera
        box=self.box@d.geom_xmat[g].reshape(3,3).T+d.geom_xpos[g]
        skin=self.skin@d.xmat[b].reshape(3,3).T+d.xpos[b]
        pos=d.cam_xpos[c]
        rot=d.cam_xmat[c].reshape(3,3)
        xyz=(np.concatenate((box,skin))-pos)@rot*np.array([1,-1,-1])
        depths=xyz[:,2]
        fx,fy,cx,cy,w,h=self.k
        if min(depths)<=self.depth_range[0] or max(depths)>=self.depth_range[1]:
            return dict(geometry_state='UNKNOWN_DEPTH_CLIP',projected_box_uvuv=None,
                        full_area_px2=None,in_frame_area_px2=None,fov_ratio=None,exterior_gap_px=None)
        uv=xyz[:,:2]/depths[:,None]*[fx,fy]+[cx,cy]
        low,high=uv.min(axis=0),uv.max(axis=0)
        # Near zero area remains unknown; full out requires an empty clipped polygon area.
        poly=outline(uv.tolist()); full=area(poly); intersection=area(crop(poly,w,h))
        if full<=1.e-6:
            state='UNKNOWN_DEGENERATE'
        elif intersection<=1.e-8:
            state='FULLY_OUT_OF_FRAME'
        elif low[0]>=-.5 and low[1]>=-.5 and high[0]<=w-.5 and high[1]<=h-.5:
            state='FULLY_IN_FRAME'
        else:
            state='PARTIALLY_OUT_OF_FRAME'
        margin=max(-.5-high[0],-.5-high[1],low[0]-(w-.5),low[1]-(h-.5))
        return dict(geometry_state=state,projected_box_uvuv=[*low.tolist(),*high.tolist()],
                    full_area_px2=full,in_frame_area_px2=intersection,
                    fov_ratio=intersection/full if full else None,exterior_gap_px=float(margin),
                    camera_world_pos_m=pos.tolist(),camera_world_rotation=rot.tolist())

def choose(preview,projector,protocol):
    np=preview.np
    start=preview.source_qpos[preview.qaddresses].copy()
    model=preview.model
    attempts=[]
    for deg,j,sign in sorted((deg,j,sign) for deg in protocol['sweep_magnitudes_deg']
                             for j in protocol['sweep_joint_indices'] for sign in (-1,1)):
        q=start.copy(); q[j]+=np.deg2rad(deg)*sign
        if any(q[i]<model.joint(f'Joint{i+1}').range[0] or q[i]>model.joint(f'Joint{i+1}').range[1] for i in range(6)):
            attempts.append(dict(joint_index=j,delta_deg=deg*sign,disposition='JOINT_LIMIT'))
            continue
        preview.pose(q)
        geo=projector.sample(preview.data)
        candidate=dict(joint_index=j,delta_deg=deg*sign,q=q.tolist(),endpoint=geo)
        if geo['geometry_state']=='FULLY_OUT_OF_FRAME' and geo['exterior_gap_px']>=protocol['endpoint_exterior_margin_px']:
            seq=[]
            for t in np.linspace(0,1,41):
                preview.pose(start+t*(q-start))
                seq.append(projector.sample(preview.data)['geometry_state'])
            candidate['line_projection_states']=seq
            if seq[0]=='FULLY_IN_FRAME' and 'PARTIALLY_OUT_OF_FRAME' in seq and all(not a.startswith('UNKNOWN') for a in seq):
                candidate['disposition']='FROZEN_CANDIDATE'
                attempts.append(candidate)
                return candidate,attempts
        candidate['disposition']='GEOMETRY_NOT_SELECTED'
        attempts.append(candidate)
    return None,attempts

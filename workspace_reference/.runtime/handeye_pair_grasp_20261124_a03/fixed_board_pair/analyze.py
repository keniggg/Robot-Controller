"""Compare two sealed fixed-board captures, using the deployed model and no ROS master."""
import argparse
import hashlib
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import rosbag
import yaml
from tf.transformations import quaternion_matrix

ROOT = Path(__file__).resolve().parents[3]
WORK = ROOT / '.worktrees/protocol-v3-upgrade'
sys.path.insert(0, str(WORK / 'src/alicia_flexible_grasp_supervisor/src'))
from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk

def no_network(event, args):
    if event in ('socket.connect','socket.bind','socket.sendto','subprocess.Popen','os.system'):
        raise RuntimeError('offline input files only')
sys.addaudithook(no_network)
cv2.setNumThreads(1)
OPT = np.eye(4)
OPT[:3,:3] = [[0,0,1],[-1,0,0],[0,-1,0]]  # camera_link <- optical
RGB, DEP, QUAL, JOINT = ('/supervisor/camera/color/image_raw','/supervisor/camera/depth/image_raw',
                         '/charuco/quality','/alicia_d/accepted_joint_states')
NAMES = [f'Joint{i}' for i in range(1,7)]
def load(p): return json.loads(p.read_bytes())
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def require(ok, why):
    if not ok: raise ValueError(why)
def angle(rot):
    return float(np.degrees(np.arccos(np.clip((np.trace(rot)-1)/2.,-1,1))))
def normal_angle(a,b):
    return float(np.degrees(np.arccos(np.clip(abs(a@b),0,1))))
def stats(vals):
    return dict(zip(('min','p50','max'),map(float,np.percentile(vals,[0,50,100]))))
def models():
    d = WORK / '.runtime/candidate_models/current_assembly_20261124_a01'
    ident = load(d/'pair_manifest.json')['pair_identity']
    model = d/'current_assembly_effective78.urdf'
    eye = d/'current_assembly_effective78_eye_on_hand.yaml'
    require(sha(model)==ident['model_sha256'] and sha(eye)==ident['handeye_sha256'],'pair hash mismatch')
    conf = yaml.safe_load(eye.read_bytes())
    p, t = conf['parameters'], conf['transformation']
    require([p[k] for k in ('robot_base_frame','robot_effector_frame','tracking_base_frame')]==['base_link','tool0','camera_link'],'eye frames')
    X = quaternion_matrix([t[k] for k in ('qx','qy','qz','qw')])
    X[:3,3]=[t[k] for k in ('x','y','z')]
    return ident, SerialUrdfFk(model.read_text(), NAMES), X

def depth_plane(depth, scale, K, C, dims):
    # Select the central board interior, then independently fit depth pixels.
    oc=np.linalg.inv(OPT)@C
    polygon=np.array([[x*dims[0],y*dims[1],0,1.] for x,y in
                      [(0.2,0.2),(0.8,0.2),(0.8,0.8),(0.2,0.8)]])
    p=(oc@polygon.T)[:3]
    require(np.all(p[2]>0),'board behind camera')
    uv=(K@p);uv=(uv[:2]/uv[2]).T
    require(np.all((uv>=0)&(uv<[depth.shape[1],depth.shape[0]])),'interior outside depth image')
    mask=np.zeros(depth.shape,np.uint8)
    cv2.fillConvexPoly(mask,np.rint(uv).astype(np.int32),1)
    y,x=np.nonzero(mask&(depth>0))
    z=depth[y,x].astype(float)*scale
    require(len(z)>=100,'too few real board depths')
    pc=np.column_stack(((x-K[0,2])/K[0,0]*z,(y-K[1,2])/K[1,1]*z,z))
    keep=np.ones(len(pc),bool)
    for _ in range(5):
        require(keep.sum()>=100,'insufficient inliers')
        center=pc[keep].mean(0); cloud=pc[keep]-center
        _,v=np.linalg.eigh(cloud.T@cloud); n=v[:,0]
        if n[2]<0:n=-n
        r=(pc-center)@n; med=np.median(r); mad=np.median(np.abs(r-med))
        keep=np.abs(r-med)<=max(2*scale,3.5*1.4826*mad)
    inliers=pc[keep];require(len(inliers)>=100,'insufficient final inliers')
    center=inliers.mean(0); cloud=inliers-center
    _,v=np.linalg.eigh(cloud.T@cloud);n=v[:,0]
    if n[2]<0:n=-n
    o=float(center@n); anchor=oc@np.array([dims[0]/2,dims[1]/2,0,1.])
    return {'normal_link':OPT[:3,:3]@n,'offset_m':o,'rgb_vs_depth_normal_deg':normal_angle(n,oc[:3,2]),
            'rgb_center_signed_to_depth_mm':float(1000*(anchor[:3]@n-o)),
            'raw_valid':len(pc),'roi_pixels':int(mask.sum()),'inliers':len(inliers),
            'p95_absolute_fit_residual_mm':float(np.percentile(abs(cloud@n),95)*1000)}

def station(path, ident, fk, eye):
    ob=path/'board_observations.json';modern=ob.exists()
    bag=path/('evidence.bag' if modern else 'station.bag')
    if not modern:ob=path/'station_frames.json'
    raw=load(ob); rows=raw['rows'] if modern else raw
    current=raw.get('model_sha256') if modern else None
    if current:
        require(current==ident['model_sha256'],'station model mismatch')
        cfg=raw['handeye']
        actual=quaternion_matrix(cfg['rotation_xyzw']);actual[:3,3]=cfg['translation_xyz']
        require(np.max(abs(actual-eye))<1e-10,'station handeye mismatch')
    require(bool(rows),f'no qualified observations in {ob}')
    if modern and 'camera_runtime_profile' in raw:profile=raw['camera_runtime_profile']
    else:profile=load(path/'camera.json')['runtime_profile'] if (path/'camera.json').exists() else None
    by={int(r['stamp_ns']):r for r in rows}
    require(len(by)==len(rows),'duplicate input timestamps')
    msg={k:{} for k in (RGB,DEP,QUAL,JOINT)}
    with rosbag.Bag(str(bag)) as recording:
        for topic,m,_ in recording.read_messages(topics=list(msg)):
            q=json.loads(m.data) if topic==QUAL else None
            ns=int(q['source_stamp_ns']) if topic==QUAL else m.header.stamp.to_nsec()
            if topic==JOINT or ns in by:
                require(ns not in msg[topic],f'duplicate timestamp at {topic}')
                msg[topic][ns]=q if topic==QUAL else m
    stamps=sorted(by.keys() & msg[RGB].keys() & msg[DEP].keys() & msg[QUAL].keys())
    require(stamps and (not modern or len(stamps)==len(rows)),'missing exact-stamp RGB-D/quality')
    data=[]; signatures=set()
    for ns in stamps:
        r=by[ns];q=r['quality'];rgb,dep=msg[RGB][ns],msg[DEP][ns]
        require(q==msg[QUAL][ns] and q['source_stamp_ns']==ns and q['pose_ok'] and q['charuco_count']>=35 and
                q['edge_clearance_px']>=20 and 0<=q['reprojection_rms_px']<=1.5 and not q.get('camera_model_change_latched') and
                not q.get('camera_model_error'),'original image quality or timestamp changed')
        require((q['board_size'],q['dictionary_id'],q['square_length_m'],q['marker_length_m'])==([12,9],'DICT_5X5_100',.015,.01125),'board geometry')
        cm=q['camera_model'];k=cm['color_intrinsics'];gen=int(cm['geometry_activation_stamp_ns'])
        require(cm['camera_frame']==rgb.header.frame_id==dep.header.frame_id=='camera_link' and gen<ns,'frame or activation')
        require(k['model']=='none' and not any(k['coeffs']) and cm['rectification']['enabled'] and
                (rgb.width,rgb.height)==(dep.width,dep.height)==(k['width'],k['height']) and
                dep.encoding=='16UC1' and not dep.is_bigendian,'RGB-D geometry')
        sig=(cm['serial_number'],gen,q['camera_model_fingerprint']);signatures.add(sig)
        if profile:
            require(str(profile['geometry_activation_stamp_ns'])==str(gen) and profile['geometry_intrinsics']==k
                    and profile['device']['serial_number']==cm['serial_number'] and profile['alignment']=={'enabled':True,'target_stream':'color'},'depth scale/config generation mismatch')
        rgbsha=hashlib.sha256(bytes(rgb.data)).hexdigest();dsha=hashlib.sha256(bytes(dep.data)).hexdigest()
        require(r.get('raw_rgb_sha256',rgbsha)==rgbsha and r.get('raw_depth_sha256',dsha)==dsha,'image payload hash')
        joints=np.asarray(r['q_rad'],float)
        if 'stationary' in r:
            st=r['stationary'];jt=int(st['accepted_stamp_ns'])
            require(st['accepted_sample_count']>=6 and np.max(st['joint_peak_to_peak_rad'])<=np.radians(.15) and
                    abs(ns-jt)<=150_000_000 and
                    np.array_equal(joints,np.asarray(st['accepted_positions_rad'])[:6]),'stationary binding')
        else:
            lo,hi=r['bracketing_joint_stamps'];jt=min((lo,hi),key=lambda t:abs(t-ns))
            require(lo<=ns<=hi and hi-lo<=200_000_000 and max(r['q_window_span_deg'])<=.15,'joint window')
        jm=msg[JOINT][jt]; require(jm.header.frame_id=='sdk_measured' and
               np.array_equal(joints,[jm.position[jm.name.index(n)] for n in NAMES]),'SDK joint evidence')
        B=fk(joints)@eye;C=np.array(r['T_camera_board'])
        require(C.shape==(4,4) and np.all(np.isfinite(C)) and np.allclose(C[3],[0,0,0,1]) and
                np.max(abs(C[:3,:3].T@C[:3,:3]-np.eye(3)))<1.e-6 and abs(np.linalg.det(C[:3,:3])-1)<1.e-6,'ChArUco rigid pose')
        if current:require(np.max(abs(B-np.array(r['T_base_camera'])))<1e-8,'loaded TF disagrees with new pair')
        K=np.array([[k['fx'],0,k['cx']],[0,k['fy'],k['cy']],[0,0,1.]])
        pl=None
        if profile:
            z=np.frombuffer(dep.data,dtype='<u2').reshape(dep.height,dep.step//2)[:,:dep.width]
            scale=float(profile['depth_scale_m_per_unit']);require(0<scale<0.02,'invalid scale')
            pl=depth_plane(z,scale,K,C,np.asarray(q['board_size'])*q['square_length_m'])
        data.append(dict(stamp_ns=ns,feedback_stamp_ns=jt,raw_rgb_sha256=rgbsha,raw_depth_sha256=dsha,
                         q_rad=joints.tolist(),TF_minus_new_maxabs=float(np.max(abs(B-np.array(r['T_base_camera'])))),
                         B=B,C=C,plane=pl))
    require(len(signatures)==1,'mixed camera setup within station')
    return data,signatures.pop(),dict(observations=str(ob),sha256=sha(ob),bag=str(bag),bag_sha256=sha(bag),
            saved_rows=len(rows),exact_raw_verified=len(stamps),model_identity_recorded=bool(current))

def pair(a,b):
    A,B=a['B'],b['B']; Ca,Cb=a['C'],b['C']
    rgb=Ca@np.linalg.inv(Cb); pred=np.linalg.inv(A)@B
    Ga=A@Ca;Gb=B@Cb; c0=Ga@np.array([.09,.0675,0,1.]);c1=Gb@np.array([.09,.0675,0,1.])
    v=dict(rgb_sweep_deg=angle(rgb[:3,:3]),predicted_sweep_deg=angle(pred[:3,:3]),
           rgb_sweep_mm=1000*np.linalg.norm(rgb[:3,3]),predicted_sweep_mm=1000*np.linalg.norm(pred[:3,3]),
           rgb_vs_fk_rotation_deg=angle(rgb[:3,:3].T@pred[:3,:3]),
           rgb_vs_fk_translation_vector_mm=1000*np.linalg.norm(rgb[:3,3]-pred[:3,3]),
           rgb_board_center_drift_mm=1000*np.linalg.norm((c0-c1)[:3]),
           rgb_board_normal_drift_deg=normal_angle(Ga[:3,2],Gb[:3,2]))
    if a['plane'] and b['plane']:
        n0=A[:3,:3]@a['plane']['normal_link'];n1=B[:3,:3]@b['plane']['normal_link']
        o0=a['plane']['offset_m']+n0@A[:3,3];o1=b['plane']['offset_m']+n1@B[:3,3]
        if n0@n1<0:n1,o1=-n1,-o1
        v['depth_board_normal_drift_deg']=normal_angle(n0,n1)
        # Common physical anchor is station A RGB board center in base coordinates.
        v['depth_plane_difference_along_A_normal_at_A_rgb_center_mm']=float(1000*((o1-n1@c0[:3])/(n0@n1)-(o0-n0@c0[:3])))
    return {k:float(x) for k,x in v.items()}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('station_a',type=Path);p.add_argument('station_b',type=Path)
    p.add_argument('--output',required=True,type=Path)
    args=p.parse_args();require(args.station_a.resolve()!=args.station_b.resolve(),'supply distinct stations')
    require(not args.output.exists(),'existing output')
    ident,fk,eye=models()
    a,sa,ia=station(args.station_a.resolve(),ident,fk,eye);b,sb,ib=station(args.station_b.resolve(),ident,fk,eye)
    require(sa==sb and a[-1]['stamp_ns']<b[0]['stamp_ns'],'mixed configuration or unordered stations')
    rows=[{'a_stamp_ns':x['stamp_ns'],'b_stamp_ns':y['stamp_ns'],'metrics':pair(x,y)} for x in a for y in b]
    aggregate={k:stats([r['metrics'][k] for r in rows]) for k in rows[0]['metrics']}
    def serial(x):
        if isinstance(x,np.ndarray):return x.tolist()
        if isinstance(x,np.generic):return x.item()
        raise TypeError(type(x).__name__)
    result=dict(stations=[ia,ib],model_identity=ident,camera_gen_ns=sa[1],camera_fingerprint=sa[2],
                samples=[a,b],pairs=rows,summary=aggregate,source_sha256=sha(Path(__file__)),
                assumptions=['Same unmoved board across both stations, as confirmed by the operator.',
                    'Cross-products reuse observations at two physical stations; spread is descriptive.',
                    'The board depth plane estimates only the board normal and normal distance.',
                    'Depth plane uses the inner 60 percent board footprint from RGB PnP, then fits measured per-pixel range.'])
    encoded=json.dumps(result,default=serial,allow_nan=False,indent=2)
    with args.output.open('x') as f:f.write(encoded+'\n')
    print(json.dumps(aggregate,indent=2))

if __name__=='__main__': main()

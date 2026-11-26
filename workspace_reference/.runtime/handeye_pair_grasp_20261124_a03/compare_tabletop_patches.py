"""Fit independent depth planes on comparable tabletop patches from a sealed bag."""
from collections import defaultdict
import json
from pathlib import Path
import socket
import sys

import numpy as np
import rosbag
import rospy
import tf2_py
from cv_bridge import CvBridge
from tf.transformations import quaternion_matrix


def no_network(*_args, **_kwargs):
    raise AssertionError('offline replay cannot connect')


socket.socket.connect = no_network
socket.socket.connect_ex = no_network
record, out = (Path(p) for p in sys.argv[1:])
audit = json.loads(next(record.glob('keyframes_audits/c89a121*.json')).read_text())
source = audit['lineage'][0]['observation_source_audit']['arrival_projection']
reference = json.loads(source['reference_binding'])
ref = np.asarray(reference['reference_support_plane_base'])
anchor = np.asarray(reference['anchor_position_base'])
optical_to_camera = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
before = (1795504134.0, 1795504142.0)
after = (1795504207.71, 1795504223.87)
windows = {'initial': before, 'reached': after}
buf = tf2_py.BufferCore(rospy.Duration(160))
topics = ['/tf_static', '/tf', '/grasp_record/camera_runtime_metadata', '/supervisor/camera/depth/image_raw']
metas, frames = [], defaultdict(list)
bridge = CvBridge()
with rosbag.Bag(str(record/'keyframes.bag')) as bag:
    for topic, message, receipt in bag.read_messages(topics=topics):
        if topic == '/tf_static':
            for t in message.transforms:
                buf.set_transform_static(t,'archive')
        elif topic == '/tf':
            for t in message.transforms:
                buf.set_transform(t,'archive')
        elif topic == topics[2]:
            m = json.loads(message.data)
            if m['status'] == 'available':
                metas.append((receipt.to_nsec(), m['parameters']))
        else:
            sec = message.header.stamp.to_sec()
            for group, (a, b) in windows.items():
                previous = frames[group][-1][0].to_sec() if frames[group] else 0.
                if a <= sec <= b and sec-previous >= .65:
                    frames[group].append((message.header.stamp, receipt.to_nsec(), message.header.frame_id,
                                          bridge.imgmsg_to_cv2(message, 'passthrough')))


def model_at(receipt):
    params = next(m for t,m in reversed(metas) if t < receipt)
    intrinsics = params['runtime_profile']['geometry_intrinsics']
    assert intrinsics['model'] == 'none'
    return tuple(params[k] for k in ('fx','fy','cx','cy','depth_scale'))


def plane_fit(points):
    original = points
    for _ in range(5):
        center = np.mean(points,axis=0)
        _, _, vectors = np.linalg.svd(points-center,full_matrices=False)
        n = vectors[-1]
        if n @ ref[:3] < 0.:
            n = -n
        residual = (original-center) @ n
        cutoff = max(.001, 3.5*1.4826*np.median(np.abs(residual-np.median(residual))))
        points = original[np.abs(residual) < cutoff]
        if len(points)<200:
            raise ValueError('insufficient surface inliers')
    return n, float(-n@center), float(np.median(np.abs((points-center)@n))), len(points)


rows = []
failures = []
profiles = set()
wedges = [(0.,2*np.pi),(0.,np.pi),(np.pi,2*np.pi)]
for group, samples in frames.items():
    for stamp, receipt, frame_id, depth in samples:
        try:
            msg = buf.lookup_transform_core('base_link','camera_link',stamp).transform
            rotation = quaternion_matrix([getattr(msg.rotation,k) for k in 'xyzw'])[:3,:3] @ optical_to_camera
            translation = np.array([getattr(msg.translation,k) for k in 'xyz'])
            model = model_at(receipt)
            profiles.add(model)
            fx,fy,cx,cy,scale = model
            assert depth.shape==(489,653) and depth.dtype==np.uint16
            uv_y,uv_x = np.nonzero(depth)
            z = depth[uv_y,uv_x] * scale
            points = np.column_stack(((uv_x-cx)*z/fx,(uv_y-cy)*z/fy,z)) @ rotation.T + translation
            xy = points[:,:2] - anchor[:2]
            dist = np.linalg.norm(xy,axis=1)
            azimuth = np.mod(np.arctan2(xy[:,1],xy[:,0]),2*np.pi)
            flat = np.abs(points @ ref[:3] + ref[3]) < .018
            for radius in (.065,.080,.095):
                for start,end in wedges:
                    keep = flat & (dist >= .044) & (dist <= radius) & (azimuth>=start) & (azimuth<end)
                    subset = points[keep]
                    if len(subset)<300:
                        continue
                    n,d,mad,count = plane_fit(subset)
                    rows.append(dict(view=group,stamp_ns=stamp.to_nsec(),camera_frame=frame_id,
                        outer_radius_m=radius,azimuth_rad=[start,end],rgbd_sampled=False,
                        point_count=len(subset),inlier_count=count,median_abs_residual_mm=mad*1000,
                        fitted_plane=[*n,d],normal_difference_to_frozen_reference_deg=float(
                            np.degrees(np.arccos(np.clip(n@ref[:3],-1,1)))),
                        signed_vertical_difference_at_anchor_mm=1000*(
                            (-d-n[:2]@anchor[:2])/n[2]-(-ref[3]-ref[:2]@anchor[:2])/ref[2])))
        except (tf2_py.TransformException, ValueError) as exc:
            failures.append(dict(view=group,stamp_ns=stamp.to_nsec(),error=str(exc)))
summary = {}
for group in windows:
    for radius in (.065,.080,.095):
        for wedge_index,wedge in enumerate(wedges):
            v = [r for r in rows if r['view']==group and r['outer_radius_m']==radius
                 and r['azimuth_rad']==list(wedge)]
            if not v:
                continue
            fields = ('normal_difference_to_frozen_reference_deg',
                      'signed_vertical_difference_at_anchor_mm','median_abs_residual_mm')
            summary[f'{group}/{radius}/{wedge_index}'] = {
                'frames':len(v), **{k:np.percentile([r[k] for r in v],[0,50,100]).tolist() for k in fields}}
result = dict(camera_profiles=list(profiles),reference_plane=ref.tolist(),
              planar_test_regions='base XY annulus near the same footprint, split into halves as sensitivity',
              evidence_limits='Uses the recorded camera profile and TF. No independent surveyed pose and no replacement for the online ring segmentation.',
              summary=summary, rows=rows,failures=failures)
with out.open('x') as stream:
    json.dump(result,stream,indent=2)
print(json.dumps(summary,indent=2))
print('unavailable',len(failures),'profiles',len(profiles))

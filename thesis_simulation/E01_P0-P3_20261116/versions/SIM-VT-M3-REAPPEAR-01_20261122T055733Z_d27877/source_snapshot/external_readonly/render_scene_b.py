#!/usr/bin/env python3
"""Render frozen SIM-E01 physical samples under one pinhole, without advancing time."""
import argparse
import contextlib
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import resource
import subprocess
import sys
import time
import traceback

import numpy as np


W, H = 653, 489
WIDE_W, WIDE_H = 1307, 979  # Integral margins on both sides.
NEAR_WINDOW_M = 0.019361
MODEL = Path('models/SIM_E02_B/carton_proxy/model.xml')
PHYSICS = Path('datasets/SIM_E02_B/physics_truth')
WRIST = 'unknown_rgbd'
TARGET = 'diagnostic_target'
TARGET_GEOM = 'carton_side_proxy'
TARGET_SKIN = 'carton_top_skin'
K_REFERENCE = dict(fx=395.7682800292969, fy=395.6027526855469,
                   cx=324.9961242675781, cy=250.833984375,
                   width=W, height=H)
VENDORS = Path('/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/project/vendor')
DEPTH_MIN_M = 0.03
DEPTH_MAX_M = 2.0


def now():
    return datetime.datetime.now(datetime.timezone.utc).isoformat()


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def write_json(path, payload):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8') as stream:
        json.dump(payload, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')


def append(stream, row):
    stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + '\n')
    stream.flush()


def history_guard(root):
    base = VENDORS.parents[1].resolve()
    if root.parent == base / 'versions' and root.name.startswith('SIM-E02-B_'):
        ident = subprocess.check_output(
            ['findmnt', '-n', '-o', 'UUID,FSTYPE,OPTIONS', '-T', str(root)],
            cwd=str(root), text=True).strip().split()
        if (len(ident) != 3 or ident[:2] != ['32eb02e3-31f1-42c4-9b1a-6af81f5751e3', 'ext4']
                or 'rw' not in ident[2].split(',')):
            raise RuntimeError(f'assigned SSD identity/writability check failed: {ident}')
        return
    if root == Path('/tmp/e02b_no_output_guard') or Path('/tmp/e02b_no_output_guard') in root.parents:
        return
    raise ValueError('Renderer writes only to current isolated SIM-E02-B workspace')


def relative(path, root):
    return str(path.relative_to(root))


def camera_intrinsics(scene_camera, width, height):
    bottom, top = float(scene_camera.frustum_bottom), float(scene_camera.frustum_top)
    center = float(scene_camera.frustum_center)
    near, far = float(scene_camera.frustum_near), float(scene_camera.frustum_far)
    halfwidth = float(scene_camera.frustum_width) or .5 * width / height * (top - bottom)
    xspan = 2 * halfwidth
    yspan = top - bottom
    if scene_camera.orthographic or not (xspan > 0 and yspan > 0 and near > 0 and far > near):
        raise ValueError('pinhole camera frustum invalid')
    # MuJoCo render_gl3.c uses GL viewport edge coordinates. Subtract 1/2 to
    # express the top-left pixel center as (0, 0), as in the source images.
    return dict(fx=near * width / xspan, fy=near * height / yspan,
                cx=(halfwidth - center) * width / xspan - .5,
                cy=top * height / yspan - .5, width=width, height=height,
                near_m=near, far_m=far, depth_unit='m',
                pixel_convention='integer coordinates at pixel centers, x right and y down',
                method='actual MuJoCo GL perspective frustum',
                nominal_camera_intrinsics=K_REFERENCE,
                nominal_minus_rendered_px={
                    'fx': K_REFERENCE['fx'] - near * width / xspan,
                    'fy': K_REFERENCE['fy'] - near * height / yspan,
                    'cx': K_REFERENCE['cx'] - (halfwidth - center) * width / xspan + .5,
                    'cy': K_REFERENCE['cy'] - top * height / yspan + .5,
                })


def projected_bounds(optical_vertices, K):
    xyz = np.asarray(optical_vertices)
    z = xyz[:, 2]
    if np.any(z <= K['near_m'] + 1e-6) or np.any(z >= K['far_m'] - 1e-6):
        return None
    u = K['fx'] * xyz[:, 0] / z + K['cx']
    v = K['fy'] * xyz[:, 1] / z + K['cy']
    return np.array([u.min(), v.min(), u.max(), v.max()])


def wholly_inside(bounds, width, height, margin=.01):
    if bounds is None:
        return False
    return bool(bounds[0] >= -.5 + margin and bounds[1] >= -.5 + margin
                and bounds[2] <= width - .5 - margin and bounds[3] <= height - .5 - margin)


def bbox(mask):
    row, col = np.where(mask)
    if not len(row):
        return None
    x, y = int(col.min()), int(row.min())
    return [x, y, int(col.max()) - x + 1, int(row.max()) - y + 1]


def quality(depth, visible, support):
    eligible = visible & support
    usable = eligible & np.isfinite(depth) & (depth >= DEPTH_MIN_M) & (depth <= DEPTH_MAX_M)
    values = depth[usable].astype(float)
    nvis, nsup = int(visible.sum()), int(eligible.sum())
    if values.size:
        p25, med, p75 = map(float, np.percentile(values, [25, 50, 75]))
        deviation = np.abs(values - med)
        mad = float(np.median(deviation))
        # Purely descriptive robust flag with a finite 1 mm floor to avoid
        # promoting renderer rounding errors to anomalies on planar surfaces.
        threshold = max(.001, 3 * 1.4826 * mad)
        anomaly = float(np.mean(deviation > threshold))
        iqr = p75 - p25
    else:
        med, mad, threshold, anomaly, iqr = None, None, None, None, None
    return dict(visible_pixels=nvis, supported_visible_pixels=nsup, valid_depth_pixels=int(values.size),
                support_fraction=nsup / nvis if nvis else None,
                valid_depth_ratio=values.size / nvis if nvis else None,
                supported_domain_valid_depth_ratio=values.size / nsup if nsup else None,
                supported_domain_missing_ratio=1 - values.size / nsup if nsup else None,
                structural_unmapped_visible_pixels=nvis - nsup,
                depth_median_m=med, depth_mad_m=mad, depth_iqr_m=iqr, anomaly_fraction=anomaly,
                anomaly_threshold_m=threshold, valid_range_m=[DEPTH_MIN_M, DEPTH_MAX_M],
                data_scope='ideal MuJoCo axial depth; no observed D405 dropout or noise model')


class Capture:
    def __init__(self, mj, model, data, cv2):
        self.mj, self.m, self.d, self.cv2 = mj, model, data, cv2
        self.cam_id = model.camera(WRIST).id
        self.body_id = model.body(TARGET).id
        self.target_geom_id = model.geom(TARGET_GEOM).id
        self.target_skin_id = model.skin(TARGET_SKIN).id
        self.display_marker_ids = [
            i for i in range(model.ngeom)
            if model.body(int(model.geom_bodyid[i])).name == 'Link6'
            and int(model.geom_type[i]) == int(mj.mjtGeom.mjGEOM_SPHERE)
            and model.geom_contype[i] == 0 and model.geom_conaffinity[i] == 0
            and np.allclose(model.geom_rgba[i],[0,1,0,1],rtol=0,atol=1e-7)
            and np.allclose(model.geom_pos[i],[-.0002,-.0003,.13118],rtol=0,atol=1e-7)
            and abs(float(model.geom_size[i,0])-.005) < 1e-7
        ]
        if len(self.display_marker_ids) > 1:
            raise ValueError('multiple copies of source A diagnostic TCP marker')
        self.geom_type = int(mj.mjtObj.mjOBJ_GEOM)
        self.skin_type = int(mj.mjtObj.mjOBJ_SKIN)
        if model.cam_ipd[self.cam_id] != 0:
            raise ValueError('nonzero IPD unsupported for exact monocular projection')
        old_near = float(model.vis.map.znear * model.stat.extent)
        model.vis.map.znear = max(old_near, NEAR_WINDOW_M) / model.stat.extent
        self.near_scope = {'before_m': old_near, 'after_m': float(model.vis.map.znear * model.stat.extent),
                           'rule': 'same renderer optical-window clipping policy as CARTON-01',
                           'changes_physics_or_camera_mount': False}
        model.vis.global_.offwidth = WIDE_W
        model.vis.global_.offheight = WIDE_H
        model.vis.quality.offsamples = 0
        self.r = mj.Renderer(model, H, W)
        self.world = mj.Renderer(model, 480, 640)
        self.wide = None
        self.actual = mj.MjvOption()
        self.actual.geomgroup[4] = 1
        self.actual.geomgroup[5] = 0
        self.actual.skingroup[3] = 1
        self.actual.flags[mj.mjtVisFlag.mjVIS_SKIN] = True
        self.solo = mj.MjvOption()
        self.solo.geomgroup[:] = 0
        self.solo.geomgroup[5] = 1
        self.solo.skingroup[:] = 0
        self.solo.skingroup[3] = 1
        self.solo.flags[mj.mjtVisFlag.mjVIS_SKIN] = True
        if not all([model.geom_group[self.target_geom_id] == 4, model.skin_group[self.target_skin_id] == 3,
                    model.geom_group[model.geom('target_obb').id] == 5,
                    np.count_nonzero(model.skin_group == 3) == 1]):
            raise ValueError('target render groups overlap unrelated geometry')
        self.scene_camera = mj.MjvCamera()
        self.scene_camera.type = mj.mjtCamera.mjCAMERA_FREE
        self.scene_camera.azimuth = 123.0
        self.scene_camera.elevation = -31.0
        self.scene_camera.distance = .85
        self.scene_initialized = False

    def printed_face(self, segmentation):
        return (segmentation[:,:,0] == self.target_skin_id) & (segmentation[:,:,1] == self.skin_type)

    def target_mask(self, segmentation):
        ids, kinds = np.moveaxis(segmentation, 2, 0)
        return ((ids == self.target_geom_id) & (kinds == self.geom_type)) | self.printed_face(segmentation)

    @contextlib.contextmanager
    def projection_scene(self):
        # Visualization group only. Physics in the source runner is complete.
        original = self.m.geom_group.copy()
        self.m.geom_group[:]=4
        self.m.geom_group[self.target_geom_id]=5
        try:
            yield
        finally:
            self.m.geom_group[:] = original

    def segmented(self, renderer):
        renderer.enable_segmentation_rendering()
        try:
            return renderer.render().copy()
        finally:
            renderer.disable_segmentation_rendering()

    def depth(self):
        self.r.enable_depth_rendering()
        try:
            return self.r.render().astype(np.float32, copy=False)
        finally:
            self.r.disable_depth_rendering()

    def occluding_geometries(self, actual, projected, visible):
        blocked = projected & ~visible
        pairs, counts = np.unique(actual[blocked], axis=0, return_counts=True)
        aggregate = dict(left_finger=0, right_finger=0, arm=0, support=0,
                         other_scene=0, unidentified=0)
        table = []
        for (ident, kind), count in zip(pairs, counts):
            name, body_name, group = None, None, 'unidentified'
            if int(kind) == self.geom_type and 0 <= int(ident) < self.m.ngeom:
                geom = self.m.geom(int(ident))
                name = geom.name or None
                body_name = self.m.body(int(self.m.geom_bodyid[int(ident)])).name
                if body_name == 'Link7': group = 'left_finger'
                elif body_name == 'Link8': group = 'right_finger'
                elif re.fullmatch(r'Link[1-6]', body_name): group = 'arm'
                elif name == 'detected_support_plane' or body_name == 'detected_support': group = 'support'
                elif body_name == 'world' and name is None and int(geom.group[0]) == 1: group = 'arm'
                else: group = 'other_scene'
            aggregate[group] += int(count)
            table.append(dict(objid=int(ident), objtype=int(kind), geom_name=name,
                              body_name=body_name, attribution=group, pixel_count=int(count)))
        return aggregate, table

    def target_vertices(self):
        # Box proxy vertices and renderer's already skinned top face positions.
        g = self.target_geom_id
        if int(self.m.geom_type[g]) != int(self.mj.mjtGeom.mjGEOM_BOX):
            raise ValueError('scope only covers frozen visual box and wrapped skin')
        signs = np.array([[x, y, z] for x in (-1., 1.) for y in (-1., 1.) for z in (-1., 1.)])
        local = signs * self.m.geom_size[g]
        cube = local @ self.d.geom_xmat[g].reshape(3,3).T + self.d.geom_xpos[g]
        scene = self.r.scene
        i = self.target_skin_id
        n = int(scene.skinvertnum[i])
        start = int(scene.skinvertadr[i])
        skin = np.asarray(scene.skinvert).reshape(-1,3)[start:start+n].copy()
        if n != 4 or not np.isfinite(skin).all():
            raise ValueError('expected four finite skinned face vertices')
        return np.concatenate([cube, skin], axis=0)

    def fov(self, projected, vertices, K):
        bounds = projected_bounds(vertices, K)
        P = int(projected.sum())
        border = bool(projected[0].any() or projected[-1].any() or
                      projected[:, 0].any() or projected[:, -1].any())
        if bounds is None:
            return dict(fov_coverage_ratio=None, fov_truncated=None, full_projection_area_px=None,
                        frustum_depth_clipped=True, target_touches_image_border=border,
                        fov_method='unavailable_near_or_far_plane_crossing',
                        projected_vertex_bounds_xyxy=None)
        out = dict(fov_coverage_ratio=None, fov_truncated=not wholly_inside(bounds,W,H,0.),
                   full_projection_area_px=None, frustum_depth_clipped=False,
                   target_touches_image_border=border, projected_vertex_bounds_xyxy=bounds.tolist())
        if not out['fov_truncated']:
            out.update(fov_method='all target visual vertices inside native raster',
                       fov_coverage_ratio=1. if P else None, full_projection_area_px=P or None)
            return out
        pad_x, pad_y = (WIDE_W-W)//2, (WIDE_H-H)//2
        if not wholly_inside(bounds+[pad_x,pad_y,pad_x,pad_y],WIDE_W,WIDE_H):
            out.update(fov_method='unavailable_target_beyond_expanded_raster')
            return out
        if self.wide is None:
            self.wide = self.mj.Renderer(self.m,WIDE_H,WIDE_W)
        self.wide.update_scene(self.d, camera=WRIST, scene_option=self.solo)
        for camera in self.wide.scene.camera:
            vdelta = (camera.frustum_top-camera.frustum_bottom)*pad_y/H
            camera.frustum_top += vdelta
            camera.frustum_bottom -= vdelta
            if camera.frustum_width:
                camera.frustum_width *= WIDE_W/W
        wide_mask = self.target_mask(self.segmented(self.wide))
        crop = wide_mask[pad_y:pad_y+H,pad_x:pad_x+W]
        if not np.array_equal(projected,crop):
            out.update(fov_method='unavailable_expanded_native_crop_mismatch',
                       fov_wide_crop_mismatch_px=int(np.count_nonzero(projected ^ crop)))
            return out
        full = int(wide_mask.sum())
        if wide_mask[0].any() or wide_mask[-1].any() or wide_mask[:,0].any() or wide_mask[:,-1].any():
            out.update(fov_method='unavailable_expanded_target_touches_border')
            return out
        out.update(fov_method='isolated expanded raster with identical native central crop',
                   fov_coverage_ratio=P/full if full else None,
                   full_projection_area_px=full or None)
        return out

    def capture(self):
        # The bright-green Link6 sphere is a measurement display marker, not
        # robot geometry. Hide only that identified marker in rendered images.
        masked_groups = self.m.geom_group[self.display_marker_ids].copy()
        self.m.geom_group[self.display_marker_ids] = 5
        try:
            return self.capture_visual_state()
        finally:
            self.m.geom_group[self.display_marker_ids] = masked_groups

    def capture_visual_state(self):
        t0 = time.perf_counter()
        before = [x.copy() for x in (self.d.qpos, self.d.qvel, self.d.act, self.d.ctrl, self.m.geom_group)]
        phys_t = float(self.d.time)
        self.r.update_scene(self.d,camera=WRIST,scene_option=self.actual)
        rgb = self.r.render().copy()
        depth = self.depth()
        actual = self.segmented(self.r)
        visible = self.target_mask(actual)
        K = camera_intrinsics(self.r.scene.camera[0],W,H)
        rot = self.d.cam_xmat[self.cam_id].reshape(3,3) @ np.diag([1,-1,-1])
        cam_pos = self.d.cam_xpos[self.cam_id].copy()
        visual_vertices = self.target_vertices()
        optical_vertices = (visual_vertices - cam_pos) @ rot
        object_center = self.d.xpos[self.body_id].copy()
        target_cam = (object_center-cam_pos) @ rot
        with self.projection_scene():
            self.r.update_scene(self.d,camera=WRIST,scene_option=self.solo)
            unoccluded = self.segmented(self.r)
            projected = self.target_mask(unoccluded)
            fov = self.fov(projected,optical_vertices,K)
        if not self.scene_initialized:
            self.scene_camera.lookat[:] = [(object_center[0]+.09)*.5, object_center[1]*.5, .17]
            self.scene_initialized = True
        self.world.update_scene(self.d,camera=self.scene_camera,scene_option=self.actual)
        global_rgb = self.world.render().copy()
        after = [self.d.qpos,self.d.qvel,self.d.act,self.d.ctrl,self.m.geom_group]
        if any(not np.array_equal(a,b) for a,b in zip(before,after)) or float(self.d.time) != phys_t:
            raise ValueError('render changed physical state')
        outside = int(np.count_nonzero(visible & ~projected))
        if outside:
            raise ValueError(f'{outside} visible target pixels outside same-state isolated projection')
        P,V = int(projected.sum()), int(visible.sum())
        occl, blocker_table = self.occluding_geometries(actual,projected,visible)
        assert sum(occl.values()) == P-V
        if P:
            mode = 'fully_occluded' if not V else ('partial_occlusion' if V<P else 'unoccluded_in_fov')
        elif fov['frustum_depth_clipped']:
            mode = 'depth_frustum_clipped_or_no_projection'
        else:
            mode = 'out_of_fov_or_no_raster_projection'
        ph = bbox(projected)
        # The computed reference K is retained despite small XML/GL rounding differences.
        camera_pose = dict(position_m=cam_pos.tolist(), rotation_to_base_optical=rot.tolist(),
                           convention='T_base_from_color_optical, camera optical axes x right y down z forward')
        metadata = dict(camera_id=WRIST,camera_intrinsics=K,camera_pose=camera_pose,
                        camera_object_distance_m=float(np.linalg.norm(target_cam)),
                        optical_axis_depth_m=float(target_cam[2]),
                        camera_target_distance_m=float(np.linalg.norm(target_cam)),
                        projected_area_px=P, visible_area_px=V, projected_bbox_xywh=ph,
                        printed_top_visible_pixels=int(self.printed_face(actual).sum()),
                        printed_top_projected_pixels=int(self.printed_face(unoccluded).sum()),
                        fov_coverage=fov['fov_coverage_ratio'],
                        bbox_width_px=ph[2] if ph else 0,bbox_height_px=ph[3] if ph else 0,
                        visible_bbox_xywh=bbox(visible), visibility_ratio=V/P if P else None,
                        occlusion_ratio=1-V/P if P else None, geometric_visibility=V/P if P else None,
                        visibility_state=mode, occlusion_sources=occl,
                        occluding_front_surfaces=blocker_table,
                        occlusion_attribution_method='first visible segmentation ID in actual raster, within isolated projection minus visible target',
                        scene_near_plane=self.near_scope,
                        omitted_nonphysical_tcp_display_geom_ids=self.display_marker_ids,
                        **fov)
        metadata['frame_render_wall_seconds'] = time.perf_counter()-t0
        return rgb,depth,global_rgb,projected,visible,metadata

    def close(self):
        for r in (self.r,self.world,self.wide):
            if r is not None:
                r.close()


def restore(mj, model, data, snapshot, i=None):
    for name in ('qpos','qvel','ctrl','act','mocap_pos','mocap_quat','qacc_warmstart'):
        if name not in snapshot:
            raise ValueError('sample bank missing '+name)
        value = snapshot[name] if i is None else snapshot[name][i]
        if getattr(data,name).shape != value.shape or not np.isfinite(value).all():
            raise ValueError('sample bank shape/nonfinite '+name)
        getattr(data,name)[:] = value
    data.time = float(snapshot['time'] if i is None else snapshot['time'][i])
    mj.mj_forward(model,data)


def write_rgb(path,array,cv2):
    if not cv2.imwrite(str(path),cv2.cvtColor(array,cv2.COLOR_RGB2BGR),[cv2.IMWRITE_PNG_COMPRESSION,2]):
        raise OSError(f'failed RGB save {path}')


def render_all(root, model_path, trial_id, mj, cv2, *, data_root=Path('datasets/SIM_E02_B'),
               result_root=Path('results/SIM_E02_B'), source_root=PHYSICS, capture_factory=Capture):
    source = root/source_root/trial_id
    state_path, input_rows = source/'sample_states.npz', source/'sampled_steps.jsonl'
    rows = [json.loads(line) for line in input_rows.read_text().splitlines() if line.strip()]
    if not rows or [int(r['frame_id']) for r in rows] != list(range(len(rows))):
        raise ValueError('frame IDs must be dense and zero-based from physical sampling')
    model, bank = mj.MjModel.from_xml_path(str(model_path)), np.load(state_path,allow_pickle=False)
    data = mj.MjData(model)
    if len(bank['time']) != len(rows):
        raise ValueError('physics rows and state bank must have identical lengths')
    restore(mj,model,data,bank,0)
    capture = capture_factory(mj,model,data,cv2)
    directories = {key:root/data_root/name/trial_id for key,name in [
        ('rgb_path','raw_rgb'),('depth_path','raw_depth'),('gt_projected_mask','gt_projected_mask'),
        ('gt_visible_mask','gt_visible_mask'),('depth_support_mask','depth_support'),('annotations','annotations')]}
    dirs = list(directories.values())
    if any(p.exists() for p in dirs):
        raise FileExistsError(f'output overlaps existing render attempt {trial_id}')
    for p in dirs:
        p.mkdir(parents=True)
    raw_scene = directories['annotations']/'global_rgb'
    raw_scene.mkdir()
    state_mask = np.ones((H,W),dtype=np.bool_)
    support_path = directories['depth_support_mask']/'support.npy'
    np.save(support_path,state_mask,allow_pickle=False)
    records = directories['annotations']/'frames.jsonl'
    vis_path = root/result_root/'visibility'/f'{trial_id}.jsonl'
    depth_path = root/result_root/'depth_quality'/f'{trial_id}.jsonl'
    for report in (vis_path,depth_path):
        report.parent.mkdir(parents=True,exist_ok=True)
    start = time.perf_counter()
    start_cpu = time.process_time()
    done = 0
    try:
        with records.open('x',encoding='utf-8') as manifest, vis_path.open('x',encoding='utf-8') as vf, depth_path.open('x',encoding='utf-8') as df:
            for i, step in enumerate(rows):
                restore(mj,model,data,bank,i)
                if abs(float(step['timestamp_sim'])-float(data.time)) > 1e-12:
                    raise ValueError('physical timestamp mismatch')
                rgb,depth,scene,projected,visible,vis = capture.capture()
                write_t0 = time.perf_counter()
                prefix = f'{i:06d}'
                paths = {}
                for key,values in [('rgb_path',rgb),('depth_path',depth),('gt_projected_mask',projected),('gt_visible_mask',visible)]:
                    dpath = directories[key]/(prefix+('.png' if key=='rgb_path' else '.npy'))
                    if key == 'rgb_path': write_rgb(dpath,values,cv2)
                    else: np.save(dpath,values,allow_pickle=False)
                    paths[key] = relative(dpath,root)
                scene_path = raw_scene/(prefix+'.png')
                write_rgb(scene_path,scene,cv2)
                paths.update(scene_path=relative(scene_path,root),depth_support_mask=relative(support_path,root),
                             depth_support_path=relative(support_path,root))
                phase = step.get('phase',step.get('simulation_phase'))
                if phase not in ('S0','S1','S2','S3','S4'):
                    raise ValueError(f'unknown physical stage {phase!r}')
                depth_meta = quality(depth,visible,state_mask)
                truth = dict(trial_id=trial_id,frame_id=i,phase=phase,timestamp_sim=float(data.time),
                             regular_sample=bool(step.get('regular_sample',True)))
                rec = {**step, **truth, **vis, **paths, 'depth_quality':depth_meta,
                       'simulation_phase':phase, 'render_timestamp_wall':now(),
                       'valid_depth_ratio':depth_meta['valid_depth_ratio'],
                       'frame_save_wall_seconds':time.perf_counter()-write_t0,
                       'full_file_units':{'rgb':'uint8 RGB PNG','depth':'float32 axial meters, saved unmasked',
                                          'gt_masks':'2-D bool, evaluation only'},
                       'chosen_depth_support':'ideal pinhole full raster',
                       'depth_noise_transfer_assumption_applied':False}
                append(manifest,rec)
                append(vf,{**truth,**vis,**{k:paths[k] for k in ['gt_projected_mask','gt_visible_mask']}})
                append(df,{**truth,**depth_meta,'depth_path':paths['depth_path'],'depth_support_mask':paths['depth_support_mask'],
                           'gt_visible_mask':paths['gt_visible_mask']})
                done += 1
        summary = dict(status='complete',trial_id=trial_id,rendered_frames=done,physical_state_rows=len(rows),
                       wall_time_sec=time.perf_counter()-start,cpu_time_sec=time.process_time()-start_cpu,
                       peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                       index_path=relative(records,root),model_path=relative(model_path,root),model_sha256=sha(model_path),
                       source_sample_state=relative(state_path,root),source_sample_state_sha256=sha(state_path),
                       source_sample_rows=relative(input_rows,root),source_sample_rows_sha256=sha(input_rows),
                       renderer_script_sha256=sha(Path(__file__).resolve()),
                       fixed_camera_name=WRIST,global_visual_camera=dict(width=640,height=480,
                          look_at=capture.scene_camera.lookat.tolist(),azimuth_deg=capture.scene_camera.azimuth,
                          elevation_deg=capture.scene_camera.elevation,distance_m=capture.scene_camera.distance),
                       visual_only_target=[TARGET_GEOM,TARGET_SKIN], depth_support='ideal full raster',
                       simulated_physics_steps_in_renderer=0, replay_kind='mj_forward on true advanced states solely for rendering',
                       renders_never_used_for_physics_control=True)
        write_json(directories['annotations']/'render_manifest.json',summary)
        print(json.dumps(summary,ensure_ascii=False),flush=True)
    except BaseException as exc:
        failure = root/result_root/'failure_cases'/f'render_{trial_id}_failed.json'
        write_json(failure,dict(trial_id=trial_id,rendered_frames=done,failing_frame=done,error=str(exc),
                                traceback=traceback.format_exc(),state_path=relative(state_path,root)))
        raise
    finally:
        capture.close()
        bank.close()


def static(root, model_path, state_path, mj, cv2):
    out = root/'results/SIM_E02_B/preflight_render'
    out.mkdir(parents=True)
    model = mj.MjModel.from_xml_path(str(model_path))
    d = mj.MjData(model)
    with np.load(state_path,allow_pickle=False) as bank:
        restore(mj,model,d,bank)
    with contextlib.closing(Capture(mj,model,d,cv2)) as c:
        rgb,depth,scene,projected,visible,details = c.capture()
        for name,data in [('rgb',rgb),('global',scene)]: write_rgb(out/f'{name}.png',data,cv2)
        for name,data in [('depth',depth),('projected',projected),('visible',visible)]: np.save(out/f'{name}.npy',data,allow_pickle=False)
        status = bool(np.any(projected) and np.any(visible) and np.any(rgb))
        details.update(status='visible' if status else 'not_visible', zero_mj_steps=True,
                       model_path=str(model_path),model_sha256=sha(model_path),
                       state_path=str(state_path),state_sha256=sha(state_path),
                       note='initialization and mj_forward used for static view only',
                       depth_quality=quality(depth,visible,np.ones_like(visible)))
        write_json(out/'preflight_render.json',details)
        print(json.dumps({k:details[k] for k in ['status','projected_area_px','visible_area_px','fov_coverage_ratio','camera_intrinsics']},ensure_ascii=False),flush=True)
        if not status:
            raise RuntimeError('target lacks visible wrist camera pixels during P2 preflight')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--trial')
    p.add_argument('--static-state',type=Path)
    p.add_argument('--model',type=Path)
    p.add_argument('--vendor-root',type=Path,default=VENDORS)
    a = p.parse_args()
    root = a.root.resolve(strict=True)
    history_guard(root)
    if (not a.trial) == (not a.static_state):
        p.error('choose exactly one of --trial or --static-state')
    if a.trial and not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,95}',a.trial):
        p.error('invalid trial identifier')
    model = a.model.resolve(strict=True) if a.model else (root/MODEL).resolve(strict=True)
    model.relative_to(root)
    state = a.static_state.resolve(strict=True) if a.static_state else None
    if state is not None:
        state.relative_to(root)
    os.environ.update(MUJOCO_GL='egl',PYOPENGL_PLATFORM='egl',LIBGL_ALWAYS_SOFTWARE='1')
    os.environ.setdefault('LP_NUM_THREADS','2')
    profile = root/'logs/SIM_E02_B'/('preflight_render' if state is not None else ('render_'+a.trial))
    profile.mkdir(parents=True,exist_ok=True)
    os.chdir(profile)
    v = a.vendor_root.resolve(strict=True)
    sys.path[:0] = [str(v/'pyopengl_3_1_7'),str(v/'mujoco-3.2.3')]
    import cv2
    import mujoco as mj
    if mj.__version__!='3.2.3':
        raise RuntimeError(f'expected frozen MuJoCo 3.2.3, found {mj.__version__}')
    cv2.setNumThreads(1)
    if state is not None:
        static(root,model,state,mj,cv2)
    else:
        render_all(root,model,a.trial,mj,cv2)


if __name__=='__main__':
    main()

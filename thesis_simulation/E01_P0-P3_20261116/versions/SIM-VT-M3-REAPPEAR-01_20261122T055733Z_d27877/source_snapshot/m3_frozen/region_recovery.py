"""Observation-only, bounded complement of frozen cumulative tracker proposals."""
import cv2
import numpy as np

from region_support_q2 import lab_bins


def appearance_vote(bins, reference):
    """Exactly reproduce the frozen Q2 per-pixel target-vote predicate."""
    if reference.target is None:
        return np.zeros(bins.shape, dtype=bool)
    target = reference.target[bins]
    context = reference.context[bins]
    return (target > 0.) & (target >= reference.odds * context)


def depth_valid(depth, support, settings):
    return (support & np.isfinite(depth) & (depth >= settings['depth_min_m']) &
            (depth <= settings['depth_max_m']))


def calibration(meta, shape):
    k = meta.get('camera_intrinsics') or {}
    if (k.get('depth_unit') != 'm' or (k.get('height'), k.get('width')) != shape
            or k.get('pixel_convention') != 'integer coordinates at pixel centers, x right and y down'):
        return None
    v = np.asarray([k.get(x, np.nan) for x in ('fx', 'fy', 'cx', 'cy')], dtype=float)
    return v if np.isfinite(v).all() and min(v[:2]) > 0 else None


def normal_map(depth, valid, k, offset, settings):
    """Returns optical points, local normals, and stable normal-support pixels."""
    fx, fy, cx, cy = k
    v, u = np.ogrid[offset[0]:offset[0] + depth.shape[0], offset[1]:offset[1] + depth.shape[1]]
    z = np.where(valid, depth, 0.).astype(np.float64)
    xyz = np.stack(((u-cx)*z/fx, (v-cy)*z/fy, z), axis=-1)
    # The central cardinal difference is defined only within one valid depth neighborhood.
    r = np.s_[1:-1, 1:-1]
    limit = np.maximum(settings['axial_floor_m'], z[r] * settings['axial_fraction'])
    stable = valid[r].copy()
    for q in (np.s_[1:-1, :-2], np.s_[1:-1, 2:], np.s_[:-2, 1:-1], np.s_[2:, 1:-1]):
        stable &= valid[q] & (np.abs(z[q] - z[r]) <= limit)
    ax = xyz[1:-1, 2:] - xyz[1:-1, :-2]
    ay = xyz[2:, 1:-1] - xyz[:-2, 1:-1]
    vec = np.cross(ax, ay)
    vec_norm = np.linalg.norm(vec, axis=-1)
    stable &= np.isfinite(vec_norm) & (vec_norm > 0.)
    normal = np.zeros_like(xyz)
    normal[r] = vec / np.where(stable, vec_norm, 1.)[...,None]
    stable_map = np.zeros(valid.shape, dtype=bool)
    stable_map[r] = stable
    return xyz, normal, stable_map


def geometry_vote(base, search, depth, valid, intrinsics, offset, settings):
    """Support requires a spatially nearby mask seed on the same local RGB-D plane."""
    zeros = np.zeros_like(base)
    if intrinsics is None or min(base.shape) < 3:
        return zeros, 'CALIBRATION_OR_RASTER_INADEQUATE'
    xyz, normals, stable = normal_map(depth, valid, intrinsics, offset, settings)
    core = zeros.copy()
    core[1:-1,1:-1] = (base[1:-1,1:-1] & base[1:-1,:-2] & base[1:-1,2:] &
                      base[:-2,1:-1] & base[2:,1:-1])
    core &= stable
    if not core.any():
        return zeros, 'NO_MASK_INTERIOR_WITH_STABLE_RGBD_NORMAL'
    distance, label = cv2.distanceTransformWithLabels(
        (~core).astype(np.uint8), cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
    lut = np.full(int(label.max()) + 1, -1, dtype=np.int64)
    lut[label[core]] = np.flatnonzero(core)
    ready = np.flatnonzero(search & stable & (distance <= settings['seed_radius_px']))
    if not len(ready):
        return zeros, 'NO_NEAR_CANDIDATE_WITH_STABLE_RGBD_NORMAL'
    seed = lut[label.ravel()[ready]]
    if np.any(seed < 0):
        raise RuntimeError('Depth seed label lookup failed')
    pc = xyz.reshape(-1,3)[ready]
    ps = xyz.reshape(-1,3)[seed]
    nc = normals.reshape(-1,3)[ready]
    ns = normals.reshape(-1,3)[seed]
    axial_bound = np.maximum(settings['axial_floor_m'], ps[:,2]*settings['axial_fraction'])
    metric_pixel = np.minimum(pc[:,2], ps[:,2]) / min(intrinsics[:2])
    plane_bound = np.minimum(axial_bound, metric_pixel*settings['plane_pixel_footprint'])
    delta = pc-ps
    product = np.einsum('ij,ij->i',nc,ns)
    accepted = ((np.abs(pc[:,2]-ps[:,2]) <= axial_bound) &
                (product >= settings['normal_dot_min']) &
                (np.abs(np.einsum('ij,ij->i',delta,ns)) <= plane_bound) &
                (np.abs(np.einsum('ij,ij->i',delta,nc)) <= plane_bound))
    zeros.ravel()[ready[accepted]] = True
    return zeros, 'EVALUATED'


def recover(base, rgb, depth, support, meta, reference, settings, eligible):
    """Additions are bounded diagnostics. Only the intersection is the main arm."""
    shape = S = depth.shape
    absence = np.zeros(S, dtype=bool)
    if base is None:
        base = absence
    output = {key:absence.copy() for key in ('appearance','geometry','joint','unknown','search')}
    output['base'] = base
    if not eligible or not base.any():
        return output, {'geometry_status':'NO_FRESH_NONANCHOR_TRACKER_CANDIDATE',
                        'appearance_reference_status':reference.anchor_status}
    v, u = np.nonzero(base)
    radius = settings['radius_px']
    pad = radius + 2
    v0,u0 = max(int(v.min())-pad,0),max(int(u.min())-pad,0)
    v1,u1 = min(int(v.max())+pad+1,shape[0]),min(int(u.max())+pad+1,shape[1])
    roi = np.s_[v0:v1,u0:u1]
    binary = base[roi]
    search = ~binary & (cv2.distanceTransform(~binary.astype(np.uint8) & 1,
                                             cv2.DIST_L2,cv2.DIST_MASK_PRECISE) <= radius)
    bins = lab_bins(np.ascontiguousarray(rgb[roi]),reference.n)
    appearance = search & appearance_vote(bins,reference)
    k = calibration(meta, shape)
    cropped_depth = depth[roi]
    valid = depth_valid(cropped_depth,support[roi],settings)
    geometry, status = geometry_vote(binary,search,cropped_depth,valid,k,(v0,u0),settings)
    joint = appearance & geometry
    sets = {'search':search,'appearance':appearance,'geometry':geometry,'joint':joint,'unknown':search & ~joint}
    for name, local in sets.items():
        output[name][roi] = local
    return output, {'geometry_status':status,'appearance_reference_status':reference.anchor_status,
                    'candidate_rgbd_depth_valid_px': int(np.count_nonzero(geometry & valid))}

from pathlib import Path
import json, hashlib
import numpy as np
import cv2

WORK = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
setup = (WORK / '.runtime/gen22_arrival_identity_replay_20261010.py').read_text().split('original_instance=')[0]
scope = {'__file__': str(WORK / '.runtime/gen22_arrival_identity_replay_20261010.py')}
exec(compile(setup, 'existing_sealed_replay_setup', 'exec'), scope)
globals().update({k:scope[k] for k in ('OUT','inp','manifest','frames','entries','cfg','tabletop','rgb_instance','anchor','last','tracker','arrays')})
from alicia_grasp_modes.measured_mask_seeds import local_surface_normals

# Read-only visual probe, conservatively inside the pale wall visible in the
# sealed first second-view RGB. It supplies no object identity or mask label.
polygon = np.array([[355,139],[399,56],[414,50],[365,138]], np.int32)
indices = [r for r in entries if r['role']=='recorded_arrival_not_online_evaluated']
rows = []
for row in (indices[0], indices[len(indices)//2], indices[-1]):
    frame = frames[row['source_stamp_ns']]
    depth, K, T = arrays(frame)
    segmented = tabletop.segment_with_support_fallback(depth,K,T,cfg,anchor=anchor,last=last,
        reference_plane_base=tracker.plane_base,prefer_current_support=True)
    matches = tabletop._matching_candidates(segmented.candidates,anchor,last,cfg)
    assert len(matches)==1
    raw = matches[0]
    # Matching helper entries may carry a score paired with the candidate.
    if isinstance(raw,tuple): raw = next(v for v in raw if hasattr(v,'mask'))
    points = tabletop._project(depth,K)
    plane = np.asarray(raw.metrics['support_plane_base'])
    pc = T.T @ plane
    heights = points @ pc[:3]+pc[3]
    valid = np.isfinite(depth)&(depth>=cfg.depth_min_m)&(depth<=cfg.depth_max_m)
    measured = valid&(heights>=cfg.foreground_min_m)&(heights<=cfg.foreground_max_m)
    support = valid&(np.abs(heights)<=cfg.support_threshold_m)
    refined = cv2.imread(str(OUT / ('crop_ab_production_'+str(row['source_stamp_ns'])+'_mask.png')),0)>0
    rawmask = raw.mask>0
    normals,reliable = local_surface_normals(points,depth,valid)
    cosine = np.abs(normals @ (pc[:3]/np.linalg.norm(pc[:3])))
    side = reliable&(cosine<=np.sqrt(.5))
    spatial = rgb_instance._observation_spatial_support(points,T,K,
        rgb_instance.freeze_observation_spatial_reference(anchor,tracker.plane_base),cfg)
    probe = np.zeros(depth.shape,np.uint8);cv2.fillPoly(probe,[polygon],1);probe=probe>0
    def stats(mask):
        def count(condition):return int(np.count_nonzero(mask&condition))
        h=heights[mask&valid]
        return dict(pixels=int(np.count_nonzero(mask)),valid_depth=count(valid),invalid_depth=count(~valid),
            current_measured_foreground=count(measured),current_support_band=count(support),
            valid_below_foreground=count(valid&(heights<cfg.foreground_min_m)),
            height_percentiles_m=(np.percentile(h,[0,5,25,50,75,95,100]).tolist() if len(h) else []),
            raw_candidate_pixels=count(rawmask),refined_pixels=count(refined),
            local_fit_reliable=count(reliable),reliable_side_orientation=count(side),
            frozen_footprint_domain_pixels=count(spatial['domain_mask']),
            rgb_valid_pixels=count(frame['rgb_valid']))
    rows.append(dict(source_stamp_ns=row['source_stamp_ns'],raw_candidate_count=len(segmented.candidates),
        unique_matching_candidates=len(matches),support_plane_base=plane.tolist(),
        raw_candidate=stats(rawmask),raw_removed_by_rgb=stats(rawmask&~refined),
        rgb_refined=stats(refined),visual_wall_probe=stats(probe),
        visual_wall_foreground_excluded=stats(probe&measured&~refined)))
report=dict(no_ros_calls=True,no_hardware_access=True,no_temperature_read=True,production_modified=False,
    raw_reference_reconstruction='Same source-bound GEN22 replay loader; anchor and last READY geometry checked against sealed statuses.',
    visual_probe_polygon_xy=polygon.tolist(),visual_probe_is_object_authority=False,
    limitations=['The visual polygon is a diagnostic human-defined interior pale-wall hypothesis, not a validated instance mask.',
        'These are three real adjacent recorded second-arrival sources, not exact online evaluated source frames.',
        'Trusted-side labels are only measured local geometry. They do not guarantee that every plausible side pixel is target.'],
    results=rows)
path=OUT/'second_view_side_depth_diagnostic.json';assert not path.exists()
path.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(dict(report=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),results=rows)))

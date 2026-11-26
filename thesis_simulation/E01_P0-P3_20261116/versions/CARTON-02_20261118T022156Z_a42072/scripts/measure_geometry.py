"""CARTON-02. Read-only independent reanalysis of fixed RGB-D observations."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

VIEWS = ("A", "repeat", "B")
DEPTHS = {"rectified": "depth_rectified_unfiltered.npy", "native": "depth_native.npy",
          "processed": "depth_processed.npy", "aligned": "depth_aligned_unfiltered.npy"}
REPEAT_CORNERS = [[293, 183], [411, 239], [394, 272], [272, 216]]
SEED = 20261118


def read(p):
    return json.loads(p.read_text())


def sha(p):
    with p.open("rb") as stream:
        return hashlib.sha256(stream.read()).hexdigest()


def dump(path, value):
    with path.open("x") as fp:
        json.dump(value, fp, ensure_ascii=False, allow_nan=False, indent=2)
        fp.write("\n")


def write_rows(path, rows):
    with path.open("x", newline="") as fp:
        writer = csv.DictWriter(fp, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def backproject(uv, z, K):
    return (np.column_stack((uv, np.ones(len(uv)))) @ np.linalg.inv(K).T) * np.asarray(z).reshape(-1, 1)


def project(xyz, K):
    if np.any(xyz[:, 2] <= 0):
        raise ValueError("point lies outside forward optical half-space")
    return (xyz @ K.T)[:, :2] / xyz[:, 2, None]


def apply(T, xyz):
    return xyz @ T[:3, :3].T + T[:3, 3]


def image_T(metadata):
    entry = metadata["T_base_from_color_optical"]["rgb"]
    if not entry["available"] or entry["direction"] != "p_base = T_base_from_color_optical @ p_color_optical":
        raise ValueError("unexpected optical transform direction")
    T = np.array(entry["T_base_from_optical"])
    if not np.allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-10):
        raise ValueError("non-rigid transform")
    return T


def fit_plane(points):
    if len(points) < 30:
        raise ValueError("too few supported points")
    p = points
    for _ in range(6):
        c = np.median(p, axis=0)
        _, _, v = np.linalg.svd(p-c, full_matrices=False)
        n = v[-1]
        residual = (points-c) @ n
        med = np.median(residual)
        mad = 1.4826 * np.median(np.abs(residual-med))
        keep = np.abs(residual-med) <= max(.0015, 3*mad)
        if keep.sum() < 30:
            break
        p = points[keep]
    c = p.mean(axis=0)
    _, _, v = np.linalg.svd(p-c, full_matrices=False)
    n = v[-1]
    if n[2] > 0:
        n = -n
    d = -float(n @ c)
    residual = points @ n + d
    mad = 1.4826 * np.median(np.abs(residual-np.median(residual)))
    inliers = np.abs(residual) <= max(.0015, 3*mad)
    return n, d, inliers, residual


def intersect(uv, K, normal, offset):
    rays = backproject(np.asarray(uv), 1.0, K)
    return rays * (-offset / (rays @ normal))[:, None]


def polygon(shape, corners):
    poly = np.zeros(shape, dtype=np.uint8)
    cv2.fillPoly(poly, [np.rint(corners).astype(np.int32)], 1)
    distance = cv2.distanceTransform(poly, cv2.DIST_L2, 5)
    return poly.astype(bool), distance


def edge_lengths(points):
    edges = np.linalg.norm(np.roll(points, -1, axis=0)-points, axis=1)*1000
    return edges, float(edges[[0, 2]].mean()), float(edges[[1, 3]].mean())


def native_points(z, profile, K):
    info = profile["native_depth_intrinsics"]
    if any(info["coeffs"]):
        raise ValueError("unexpected native-depth distortion")
    kd = np.array([[info["fx"], 0, info["cx"]], [0, info["fy"], info["cy"]], [0, 0, 1.]])
    yy, xx = np.nonzero(z > 0)
    dep = z[yy, xx]
    uv = np.column_stack((xx, yy))
    extr = profile["depth_to_color_extrinsics"]
    rd = np.array(extr["rotation_column_major"]).reshape((3, 3), order="F")
    tc = np.array(extr["translation_m"])
    pc = backproject(uv, dep, kd) @ rd.T + tc
    ok = pc[:, 2] > 0
    return pc[ok], np.rint(project(pc[ok], K)).astype(int), uv[ok]


def triple(values):
    return np.quantile(values, [0, .5, 1]).tolist()


def collect_frame(view, fid, folder, corners, support, output, rng):
    upstream = read(folder/"upstream_metadata.json")
    meta = read(folder/"metadata.json")
    K = np.array(meta["geometry"]["K"], dtype=float)
    scale = upstream["depth_scale_m_per_unit"]
    if support.shape != tuple(meta["depth_processed"]["shape"]):
        raise ValueError("depth support shape mismatch")
    poly, distance = polygon(support.shape, corners)
    rows = []
    cases = {}
    for domain, filename in DEPTHS.items():
        if domain == "aligned":
            # Alignment and discrete raster mapping are audited independently. Fitting
            # the exact same values twice would merely reweight by map quantization.
            continue
        z = np.load(folder/filename, allow_pickle=False).astype(float)*scale
        if domain == "native":
            p, rect_uv, source_uv = native_points(z, upstream["profile"], K)
            ix, iy = rect_uv.T
            inside = (ix>=0)&(ix<support.shape[1])&(iy>=0)&(iy<support.shape[0])
            p, rect_uv, source_uv = p[inside], rect_uv[inside], source_uv[inside]
            ix, iy = rect_uv.T
            close = poly[iy, ix] & (p[:, 2] > .03) & (p[:, 2] < 2.)
            p, rect_uv, source_uv = p[close], rect_uv[close], source_uv[close]
        else:
            mask = poly & support & (z > .03) & (z < 2.) & np.isfinite(z)
            y, x = np.nonzero(mask)
            rect_uv = np.column_stack((x, y))
            p = backproject(rect_uv, z[y, x], K)
            source_uv = rect_uv
        ix, iy = rect_uv.T
        inner = distance[iy, ix] > 8
        n, d, keep, res = fit_plane(p[inner])
        observed = intersect(corners, K, n, d)
        ep, long, short = edge_lengths(observed)
        rms = float(np.sqrt(np.mean(res[keep]**2)))
        samples = rng.uniform(-3, 3, (1000, 4, 2)) + corners
        ray = backproject(samples.reshape(-1, 2), 1.0, K).reshape(1000, 4, 3)
        shift = rng.uniform(-max(rms, .00005), max(rms, .00005), len(samples))
        sample_xyz = ray*(-(d+shift)[:, None]/(ray@n))[:, :, None]
        lengths = np.linalg.norm(np.roll(sample_xyz, -1, axis=1)-sample_xyz, axis=2)*1000
        pair_avg = np.column_stack((lengths[:, [0, 2]].mean(1),lengths[:, [1, 3]].mean(1)))
        centroid = p[inner][keep].mean(0)
        row = dict(view=view, frame_id=fid, depth_domain=domain, source_depth_path=str(folder/filename),
                   source_metadata_path=str(folder/"metadata.json"), source_upstream_path=str(folder/"upstream_metadata.json"),
                   corners_px=corners.tolist(), corners_3d_m=observed.tolist(), corners_depth_m=observed[:,2].tolist(),
                   edges_mm=ep.tolist(), long_mm=long, short_mm=short,
                   edge_unit_vectors_optical=((np.roll(observed,-1,axis=0)-observed)/(ep[:,None]/1000)).tolist(),
                   normal=n.tolist(), offset_m=d, rms_mm=rms*1000,
                   raw_roi_count=len(p), fit_input_count=int(inner.sum()), filtered_count=int(keep.sum()),
                   fit_outlier_fraction=float(1-keep.mean()),
                   valid_fraction=None if domain=="native" else float(len(p)/(poly & support).sum()),
                   fit_roi_supported_valid_fraction=None if domain=="native" else float(inner.sum()/((distance>8)&support).sum()),
                   top_roi_area_px=int(poly.sum()), top_supported_px=int((poly&support).sum()),
                   centroid_camera_m=centroid.tolist(), centroid_base_m=apply(image_T(meta),centroid[None])[0].tolist(),
                   sensitivity_p025_p975_mm=np.quantile(pair_avg,[.025,.975],axis=0).tolist(),
                   pointcloud_path=f"datasets/geometry/{view}_{fid}.npz")
        rows.append(row)
        prefix = "" if domain=="rectified" else domain+"_"
        cases.update({prefix+"raw_roi_xyz_m":p.astype(np.float32),
                      prefix+"raw_roi_rect_uv_px":rect_uv.astype(np.int16),
                      prefix+"raw_roi_source_uv_px":source_uv.astype(np.int16),
                      prefix+"filtered_xyz_m":p[inner][keep].astype(np.float32),
                      prefix+"fit_residual_m":res.astype(np.float32),
                      prefix+"normal":n,prefix+"plane_offset_m":d,
                      prefix+"centroid_m":centroid,prefix+"corners_3d_m":observed})
    cases.update(corners_px=corners, K=K, T_base_from_optical=image_T(meta))
    with (output/f"{view}_{fid}.npz").open("xb") as fp:
        np.savez_compressed(fp, **cases)
    return rows


def angle(a,b):
    return float(np.rad2deg(np.arccos(np.clip(np.asarray(a) @ np.asarray(b), -1, 1))))


def vstats(delta):
    norms = np.linalg.norm(delta,axis=1)
    return dict(n=len(norms), norm_min_median_max_px=triple(norms),
                mean_delta_xy_px=np.mean(delta,axis=0).tolist(),
                median_delta_xy_px=np.median(delta,axis=0).tolist())


def choose_erosion(z, K, corners, support):
    poly, dist = polygon(z.shape, corners)
    base = poly & support & (z > .03) & (z < 2.)
    rows = {}
    for radius in (0, 4, 8, 12, 16):
        y,x = np.nonzero(base & (dist > radius))
        pts = backproject(np.column_stack((x,y)), z[y,x], K)
        n,d,inl,res = fit_plane(pts)
        inter = intersect(corners,K,n,d)
        _,long,short = edge_lengths(inter)
        rows[str(radius)] = dict(raw_points=len(pts),inliers=int(inl.sum()),long_mm=long,short_mm=short,
                                 normal=n.tolist(), offset_m=d, xyz_m=inter.tolist(),
                                 rms_mm=float(1000*np.sqrt(np.mean(res[inl]**2))))
    return rows


def feature_points(gray, mask):
    # Input raster is not changed for any geometry. Upscaling solely for
    # subpixel SIFT features yields consistently dense, small-patch descriptors.
    ups = cv2.resize(gray,None,fx=2,fy=2,interpolation=cv2.INTER_LINEAR)
    m = cv2.resize(mask.astype(np.uint8)*255,None,fx=2,fy=2,interpolation=cv2.INTER_NEAREST)
    return cv2.SIFT_create(contrastThreshold=.014,edgeThreshold=13).detectAndCompute(ups,m)


def pairs_for(gray1, gray2, mask1, mask2):
    ka,da = feature_points(gray1,mask1)
    kb,db = feature_points(gray2,mask2)
    if da is None or db is None or min(len(ka), len(kb)) < 2:
        return []
    matcher = cv2.BFMatcher()
    def ranked(x,y):
        return {a.queryIdx:(a.trainIdx,a.distance/b.distance) for a,b in matcher.knnMatch(x,y,k=2)
                if b.distance > 0 and a.distance/b.distance < .85}
    xa, xb = ranked(da,db), ranked(db,da)
    candidates = []
    for i,(j,r) in xa.items():
        if j in xb and xb[j][0] == i:
            candidates.append((max(r,xb[j][1]),np.array(ka[i].pt)/2,np.array(kb[j].pt)/2))
    accepted = []
    for candidate in sorted(candidates,key=lambda t:t[0]):
        _,x,y = candidate
        if any(np.linalg.norm(x-ex)<3 or np.linalg.norm(y-ey)<3 for _,ex,ey in accepted):
            continue
        accepted.append(candidate)
    return accepted


def split_fit(x,y):
    # Deterministic spatial separation at the scale of a 10 px local raster cell.
    # Cells, not random multiple orientations at one feature, are held out first.
    cells = np.floor(x/10).astype(int)
    hold = ((cells[:,0]*11+cells[:,1]*7) % 4 == 0)
    if hold.sum() < 5:
        order = np.argsort(x[:,0]*100+x[:,1])
        hold = np.zeros(len(x),dtype=bool)
        hold[order[::4]]=True
    if (~hold).sum()<8 or hold.sum()<3:
        return None,hold,np.zeros(len(x),bool),None
    cv2.setRNGSeed(SEED)
    H, inlier = cv2.findHomography(x[~hold],y[~hold],cv2.RANSAC,2.2)
    if H is None:
        return None,hold,np.zeros(len(x),bool),None
    training_inliers = np.zeros(len(x),dtype=bool)
    training_inliers[~hold] = inlier[:,0].astype(bool)
    warped = cv2.perspectiveTransform(x[None],H)[0]
    return H,hold,training_inliers,warped


def match_section(A,B,K,relative,depths,corners,top_planes,rgb,scope):
    masks = []
    for v in (A,B):
        c = corners[v].astype(np.int32)
        shape = rgb[v].shape[:2]
        p,d = polygon(shape,c)
        if scope == "printed_face":
            mask = d>5
        else:
            excluded = cv2.dilate(p.astype(np.uint8),np.ones((41,41),np.uint8)).astype(bool)
            mask = np.zeros(shape,bool)
            y0,y1,x0,x1 = (105,455,170,580) if v=="A" else (100,478,125,596)
            mask[y0:y1,x0:x1]=True
            mask &= ~excluded
        masks.append(mask)
    gray = [cv2.cvtColor(rgb[v], cv2.COLOR_BGR2GRAY) for v in (A,B)]
    matches = pairs_for(*gray,*masks)
    def depth_at(image,uv):
        px,py = np.rint(uv).astype(int)
        patch = image[max(0,py-2):py+3,max(0,px-2):px+3]
        valid = patch[(patch>.03)&(patch<2)]
        return None if len(valid)<5 else float(np.median(valid))
    rows = []
    for rank, x, y in matches:
        za, zb = depth_at(depths[A],x), depth_at(depths[B],y)
        if za is None or zb is None:
            continue
        xyz = backproject(x[None],za,K[A])
        pred_xyz = apply(relative,xyz)
        if pred_xyz[0,2]<=0:
            continue
        pred = project(pred_xyz,K[B])[0]
        # Broad anti-alias prior, ~3x original corner residual; never fit geometry
        # or filter by small error. RANSAC uses only independent descriptor matches.
        if np.linalg.norm(pred-y) > 45:
            continue
        if scope == "printed_face":
            n,d = top_planes[A]
            z_plane = intersect(x[None],K[A],n,d)
            pred_plane = project(apply(relative,z_plane),K[B])[0]
        else:
            pred_plane = None
        rows.append(dict(a_px=x.tolist(),b_px=y.tolist(),rank=rank,source_axial_m=za,target_axial_m=zb,
                         predicted_b_px=pred.tolist(),point_predicted_b_z_m=float(pred_xyz[0,2]),
                         plane_predicted_b_px=None if pred_plane is None else pred_plane.tolist()))
    if len(rows)<8:
        return dict(method_scope=scope,n_candidates=len(rows),matches=rows,homography=None)
    x = np.array([r["a_px"] for r in rows]); y = np.array([r["b_px"] for r in rows])
    H, held, inliers, warp = split_fit(x,y)
    if H is None:
        return dict(method_scope=scope,n_candidates=len(rows),matches=rows,homography=None)
    for i,row in enumerate(rows):
        row.update(split="held_out" if held[i] else "train",train_inlier=bool(inliers[i]),
                   h_predicted_b_px=warp[i].tolist(),h_residual_px=float(np.linalg.norm(warp[i]-y[i])),
                   point_residual_px=float(np.linalg.norm(row["predicted_b_px"]-y[i])))
    pp = np.array([r["predicted_b_px"] for r in rows])
    corner_warp = cv2.perspectiveTransform(corners[A][None].astype(float),H)[0]
    holdout = dict(homography=vstats(warp[held]-y[held]),recorded_tf_local_depth=vstats(pp[held]-y[held]),
                   held_out_total=int(held.sum()),training_inlier_total=int(inliers.sum()))
    if scope=="printed_face":
        zz = np.array([r["plane_predicted_b_px"] for r in rows])
        holdout["recorded_tf_fitted_source_plane"] = vstats(zz[held]-y[held])
    return dict(method_scope=scope,n_candidates=len(rows),matches=rows,homography=H.tolist(),
                holdout=holdout,A_original_corner_to_B_homography_px=corner_warp.tolist(),
                geometry_prior="broad 45 px maximum from measured depth and recorded TF, rejects gross repeat-print mismatches",
                fit_scope="2D same-plane hypothesis; held matches excluded before RANSAC, no truth or SE3 claim")


def compare_corner_rows(corners, projection, mapped, old):
    rows = []
    for i, (ob,pred,mp,legacy) in enumerate(zip(corners["B"],projection,mapped,old)):
        dx,dy = pred-ob
        rows.append(dict(corner_id=i, frame_A="000000",frame_B="000000",
            A_annotation_x_px=float(corners["A"][i,0]),A_annotation_y_px=float(corners["A"][i,1]),
            B_observed_x_px=float(ob[0]),B_observed_y_px=float(ob[1]),
            B_projected_x_px=float(pred[0]),B_projected_y_px=float(pred[1]),
            B_residual_dx_px=float(dx),B_residual_dy_px=float(dy),B_residual_norm_px=float(np.hypot(dx,dy)),
            B_old_projected_x_px=float(legacy[0]),B_old_projected_y_px=float(legacy[1]),
            B_projected_z_m=float(mp[2]),pixel_domain="rectified_653x489",
            transform="inv(T_base_from_B_color_optical) @ T_base_from_A_color_optical"))
    return rows


def m(ds):
    return float(np.median(ds))


def main(root, prior):
    cv2.setNumThreads(1)
    cross = root/"results/cross_view"
    repro = root/"results/reprojection"
    clouds = root/"datasets/geometry"
    for out in (cross,repro,clouds):
        out.mkdir(parents=True,exist_ok=True)
        if any(out.iterdir()):
            raise FileExistsError(f"refusing to overwrite results in {out}")
    old = read(prior/"results/geometry/geometry_config.json")
    index = read(prior/"datasets/carton_real/index.json")
    source = read(prior/"results/geometry/geometry_source_manifest.json")
    frozen = {Path(x["path"]): x["sha256"] for x in source}
    all_rows = []
    used = {}
    frames0, rgb, K, rawK, camera_T, corner_config = {},{}, {}, {},{}, {}
    rng = np.random.default_rng(SEED)
    support_path = prior.parent.parent/"camera_history/quality_analysis/history_masks/rectification_support.npz"
    with np.load(support_path,allow_pickle=False) as n:
        support = n["depth_support_mask"].astype(bool)
    checked = [support_path,prior/"results/geometry/geometry_config.json",
               prior/"results/geometry/geometry_source_manifest.json",
               prior/"results/geometry/geometry_summary.json",
               prior/"results/geometry/geometry_results.json",
               *(prior/f"results/geometry/{v}_planes_camera_m.npz" for v in ("A","B")),
               prior/"datasets/carton_sim_v3/E_recorded_B_texture/diagnostics.json",
               prior/"datasets/carton_real/index.json"]
    used.update({str(p):sha(p) for p in checked})
    for v in VIEWS:
        cs = old["views"][v]["corners_xy"] if v in old["views"] else REPEAT_CORNERS
        corner_config[v] = {"corners_px":cs,
                            "source":"CARTON-01 outline candidate" if v in old["views"] else "CARTON-02 enlarged repeat 000000 re-pick informed by A",
                            "scope":"pending_review same-burst polygon propagated, no semantic GT"}
    corners = {v:np.array(corner_config[v]["corners_px"],float) for v in VIEWS}
    for entry in index:
        view = entry["burst"].split("_")[0]; fid = entry["frame_id"]
        fold = Path(entry["origin"]["rgb.png"]["source_path"]).parent
        frame_manifest = fold/"manifest.json"
        source_index=read(frame_manifest)["files"]
        used[str(frame_manifest)]=sha(frame_manifest)
        for filename in (*DEPTHS.values(),"metadata.json","upstream_metadata.json","rgb.png"):
            p = fold/filename
            h = sha(p)
            expected = [frozen.get(p),entry["origin"].get(filename,{}).get("sha256"),
                        source_index.get(filename,{}).get("sha256")]
            expected = [pin for pin in expected if pin]
            if not expected or any(h != pin for pin in expected):
                raise ValueError(f"source missing its SHA or disagrees {p}")
            used[str(p)] = h
        all_rows.extend(collect_frame(view,fid,fold,corners[view],support,clouds,rng))
        if fid == "000000":
            frames0[view]=fold
            rgb[view]=cv2.imread(str(fold/"rgb.png"))
            j=read(fold/"metadata.json")
            depth_info=j["geometry"]["rectification"]["source_intrinsics"]
            rawK[view]=np.array([[depth_info["fx"],0,depth_info["cx"]],[0,depth_info["fy"],depth_info["cy"]],[0,0,1.]])
            K[view]=np.array(j["geometry"]["K"])
            camera_T[view]=image_T(j)
    if set(frames0)!=set(VIEWS) or len(all_rows)!=90:
        raise ValueError("expected 3x10 source frames and three fitted domains")
    settings=dict(seed=SEED, corners=corner_config, top_erode_px=8, allowed_depth_m=[.03,2.0],
        robust_fit_threshold_m=.0015, roi_erosion_diagnostic_px=[0,4,8,12,16],
        monte_carlo_corner_independent_uniform_px=[-3,3], draws_per_frame=1000,
        plane_offset_variation_within_observed_residual_rms=True,
        sensitivity_is_conditional_not_confidence=True, feature_descriptor="SIFT on 2x rectified grayscale",
        feature_ratio=.85, feature_mutual=True, min_feature_spacing_px=3,
        matching_coarse_tf_depth_prior_px=45, feature_fit_ransac_px=2.2, feature_split="10 px spatial cells, deterministic holdout",
        manual_reference="manual or visual corner candidates, pending_review",
        frames_scope="three short bursts; no independent instance or dynamic alignment")
    dump(cross/"geometry_config.json",settings)
    dump(cross/"geometry_frames.json",all_rows)
    dump(cross/"geometry_inputs.json",used)
    aggregate=[]
    former = read(prior/"results/geometry/geometry_summary.json")
    for view in VIEWS:
        for dom in ("rectified","native","processed"):
            rows=[q for q in all_rows if q["view"]==view and q["depth_domain"]==dom]
            old_summary=next((r for r in former if r["view"]==view and r["source"]==DEPTHS[dom]),None)
            long=triple([r["long_mm"] for r in rows]); short=triple([r["short_mm"] for r in rows])
            intervals=np.array([r["sensitivity_p025_p975_mm"] for r in rows])
            aggregate.append(dict(view=view,depth_domain=dom,frames=len(rows),
                long_mm_min_median_max=long,short_mm_min_median_max=short,
                burst_wide_sensitivity_low_high_mm=[intervals[:,0,:].min(0).tolist(),intervals[:,1,:].max(0).tolist()],
                plane_rms_mm_median=m([r["rms_mm"] for r in rows]),
                fit_outlier_fraction_median=m([r["fit_outlier_fraction"] for r in rows]),
                valid_fraction_median=None if dom=="native" else m([r["valid_fraction"] for r in rows]),
                original_median_delta_mm=None if old_summary is None else
                    [long[1]-old_summary["long_mm_min_median_max"][1],short[1]-old_summary["short_mm_min_median_max"][1]]))
    dump(cross/"geometry_summary.json",aggregate)
    first={(r["view"],r["depth_domain"]):r for r in all_rows if r["frame_id"]=="000000"}
    rect_depth={v:np.load(frames0[v]/DEPTHS["rectified"],allow_pickle=False)*
        read(frames0[v]/"upstream_metadata.json")["depth_scale_m_per_unit"] for v in VIEWS}
    relative = np.linalg.inv(camera_T["B"])@camera_T["A"]
    source_points=np.array(first["A","rectified"]["corners_3d_m"])
    mapped=apply(relative,source_points)
    projected=project(mapped,K["B"])
    old_diag=read(prior/"datasets/carton_sim_v3/E_recorded_B_texture/diagnostics.json")
    old_proj=np.array(old_diag["predicted_polygon_xy_px"])
    residual_rows=compare_corner_rows(corners,projected,mapped,old_proj)
    write_rows(repro/"residual_vectors.csv",residual_rows)
    top={v:(np.array(first[v,"rectified"]["normal"]),first[v,"rectified"]["offset_m"]) for v in VIEWS}
    archive_comparison={}
    for view in ("A","B"):
        with np.load(prior/f"results/geometry/{view}_planes_camera_m.npz",allow_pickle=False) as frozen_plane:
            rf=first[view,"rectified"]
            archive_comparison[view]=dict(corner_m_max=float(np.linalg.norm(
                np.asarray(rf["corners_3d_m"])-frozen_plane["corner_points"],axis=1).max()),
                plane_normal_abs_max=float(np.max(np.abs(np.asarray(rf["normal"])-frozen_plane["top_n"]))),
                plane_offset_m_abs=float(abs(rf["offset_m"]-frozen_plane["top_d"])),
                reproduced_fit_input_count=rf["fit_input_count"],prior_fit_input_count=len(frozen_plane["top_points"]))
    by_erode={v:choose_erosion(rect_depth[v],K[v],corners[v],support) for v in VIEWS}
    ab = {"printed_face":match_section("A","B",K,relative,rect_depth,corners,top,rgb,"printed_face"),
          "table_context":match_section("A","B",K,relative,rect_depth,corners,top,rgb,"table_context")}
    dump(cross/"feature_correspondence.json",ab)
    inputs=[]
    def add(label,xyz,kk=K["B"]):
        uv=project(apply(relative,np.array(xyz)),kk)
        inputs.append(dict(label=label,projected_xy_px=uv.tolist(),
            movement_from_baseline_px=np.linalg.norm(uv-projected,axis=1).tolist(),**vstats(uv-corners["B"])))
    add("frozen_rectified_tf",source_points)
    for dom in ("native","processed"):
        add(f"{dom}_source_plane",first["A",dom]["corners_3d_m"])
    for k,v in by_erode["A"].items():
        add(f"source_erosion_{k}px",v["xyz_m"])
    add("wrong_raw_K_destination_only_discrete_shift",source_points,rawK["B"])
    wrong=intersect(corners["A"],rawK["A"],*top["A"])
    add("wrong_raw_K_source_and_destination_no_coordinate_conversion",wrong,rawK["B"])
    for scale in (.99,1.01):
        add(f"synthetic_source_axial_scale_{scale}",source_points*scale)
    ch = ab["printed_face"].get("A_original_corner_to_B_homography_px")
    if ch is not None:
        point_compare=np.asarray(ch)
        corner_appearance_vs_manual=vstats(point_compare-corners["B"])
        corner_tf_vs_appearance=vstats(projected-point_compare)
        consistent_xyz=intersect(point_compare,K["B"],*top["B"])
        consistent_edges,consistent_long,consistent_short=edge_lengths(consistent_xyz)
        same_outline_diagnostic=dict(B_feature_mapped_A_outline_px=ch,
            B_recorded_projected_minus_feature_xy_px=(projected-point_compare).tolist(),
            B_feature_minus_hand_candidate_xy_px=(point_compare-corners["B"]).tolist(),
            B_same_outline_edges_mm=consistent_edges.tolist(),
            B_same_outline_long_short_mm=[consistent_long,consistent_short],
            B_original_outline_long_short_mm=[first["B","rectified"]["long_mm"],first["B","rectified"]["short_mm"]],
            A_original_outline_long_short_mm=[first["A","rectified"]["long_mm"],first["A","rectified"]["short_mm"]],
            important="output is extrapolation from printed-face feature fit; no edge label or dimensional truth")
    else:
        corner_appearance_vs_manual=corner_tf_vs_appearance=same_outline_diagnostic=None
    rng=np.random.default_rng(SEED)
    lower,upper=np.full(4,np.inf),np.zeros(4)
    mc_a = corners["A"]+rng.uniform(-3,3,(4096,4,2))
    mc_b = corners["B"]+rng.uniform(-3,3,(4096,4,2))
    mc_rays=backproject(mc_a.reshape(-1,2),1,K["A"])
    n,d=top["A"]
    mc_pts=mc_rays*(-d/(mc_rays@n))[:,None]
    mc_px=project(apply(relative,mc_pts),K["B"]).reshape(-1,4,2)
    mc_norm=np.linalg.norm(mc_px-mc_b,axis=2)
    diff3=mapped-np.array(first["B","rectified"]["corners_3d_m"])
    keys={
      "residual_sign":"projected minus visually picked B candidate",
      "relative_B_from_A":relative.tolist(),
      "prior_frozen_npz_reproduction":archive_comparison,
      "old_source_A_approximation":"previous same source plane, without running renderer",
      "original_polygon_max_point_difference_px":float(np.linalg.norm(projected-old_proj,axis=1).max()),
      "frozen_baseline":inputs[0],
      "corner_fit_3d_A_in_B_minus_B_corners_mm":(diff3*1000).tolist(),
      "frame0_plane_roi_erosion":by_erode,
      "comparison_branches":inputs,
      "K_equal_across_bursts":all(np.array_equal(K["A"],K[v]) for v in VIEWS),
      "conditional_corner_pm3px_sensitivity_norm_p025_p50_p975_px":np.quantile(mc_norm,[.025,.5,.975],axis=0).tolist(),
      "feature_homography_vs_B_outline_candidates":corner_appearance_vs_manual,
      "metadata_projection_vs_feature_homography_corners":corner_tf_vs_appearance,
      "same_outline_feature_mapped_diagnostic":same_outline_diagnostic,
      "diagnostic_scope":"conditional opposite-side comparison; pose/hand eye/depth bias not isolated by one plane and absent truth"
    }
    dump(repro/"diagnostics.json",keys)
    r_a = first["A","rectified"]; r_r = first["repeat","rectified"]
    norm_a=np.array(r_a["normal"]); norm_r=np.array(r_r["normal"])
    overlay=match_section("A","repeat",K,np.linalg.inv(camera_T["repeat"])@camera_T["A"],rect_depth,corners,top,rgb,"printed_face")
    ab_repeats = {"A_repeat_relative_transform":(np.linalg.inv(camera_T["repeat"])@camera_T["A"]).tolist(),
       "A_repeat_corner_deltas_px":(corners["repeat"]-corners["A"]).tolist(),
       "A_repeat_top_roi_area_px":[r_a["top_roi_area_px"],r_r["top_roi_area_px"]],
       "A_repeat_filtered_centroid_difference_xyz_mm":((np.array(r_a["centroid_camera_m"])-np.array(r_r["centroid_camera_m"]))*1000).tolist(),
       "A_repeat_first_plane_normal_angle_deg":angle(norm_a,norm_r),
       "A_repeat_first_center_axial_delta_mm":1000*(r_a["centroid_camera_m"][2]-r_r["centroid_camera_m"][2]),
       "A_repeat_image_features":overlay,
       "A_repeat_long_short_medians_mm":{q["view"]:[q["long_mm_min_median_max"][1],q["short_mm_min_median_max"][1]]
        for q in aggregate if q["depth_domain"]=="rectified" and q["view"] in ["A","repeat"]},
       "same_top_roi_comparison":{}}
    poly, dd = polygon(support.shape,corners["A"])
    common = (dd>8)&support
    for v in ("A","repeat"):
        zs=rect_depth[v]
        ok=common&(zs>.03)&(zs<2.)
        y,x=np.nonzero(ok)
        ps=backproject(np.column_stack((x,y)),zs[y,x],K[v])
        n,d,kept,res=fit_plane(ps)
        ab_repeats["same_top_roi_comparison"][v]=dict(valid_fraction=float(ok.sum()/common.sum()),
            center_xyz_m=ps[kept].mean(0).tolist(), plane_normal=n.tolist(), median_depth_m=m(zs[ok]))
    dump(cross/"repeat_comparison.json",ab_repeats)
    report_dir=root/"reports"
    report_dir.mkdir(exist_ok=True)
    geometry_report(report_dir/"CARTON-02_重投影残差专项分析.md",residual_rows,keys,ab)
    print(json.dumps(dict(rows=len(all_rows),clouds=30,residuals=[r["B_residual_norm_px"] for r in residual_rows],
        prior_max_difference=keys["original_polygon_max_point_difference_px"],
        feature_holdout={k:v.get("holdout") for k,v in ab.items()}),ensure_ascii=False))


def geometry_report(path, rows, d, f):
    columns=["|角点|B 手选候选 (x,y) px|B 预测 (x,y) px|差向量 Δx, Δy px|范数 px|",
             "|---:|---|---|---|---:|"]
    for row in rows:
        columns.append(
            f'|{row["corner_id"]}|{row["B_observed_x_px"]:.0f}, {row["B_observed_y_px"]:.0f}'
            f'|{row["B_projected_x_px"]:.3f}, {row["B_projected_y_px"]:.3f}'
            f'|{row["B_residual_dx_px"]:+.3f}, {row["B_residual_dy_px"]:+.3f}'
            f'|{row["B_residual_norm_px"]:.3f}|')
    table = "\n".join(columns)
    fore=f["printed_face"]["holdout"]
    context=f["table_context"]["holdout"]
    h=fore["homography"]["norm_min_median_max_px"]
    rec=fore["recorded_tf_fitted_source_plane"]["norm_min_median_max_px"]
    same=d["same_outline_feature_mapped_diagnostic"]
    choose=d["feature_homography_vs_B_outline_candidates"]["median_delta_xy_px"]
    remaining=d["metadata_projection_vs_feature_homography_corners"]["median_delta_xy_px"]
    b0,b1 = same["B_original_outline_long_short_mm"][1],same["B_same_outline_long_short_mm"][1]
    br={t["label"]:max(t["movement_from_baseline_px"]) for t in d["comparison_branches"]}
    text=f"""# CARTON-02 重投影残差专项分析

**历史残差已复现。B 轮廓标注与 A 顶面可识别印刷特征对应的边界不一致，能解释大部分纵向误差。** 相机链在共同印刷特征上的残差仍为数像素。缺少独立标定板、外部手眼真值与物体静置证明，剩余误差无法唯一归因。

原始 A、B 首帧均为 653×489 矫正域。由 A 的 8 px 腐蚀候选顶面支持深度拟合平面，沿 A 候选角点射线求交，通过 inv(T_base_from_B) @ T_base_from_A 转到 B 光学系，用 B 的同域 K 投影。方向 x 向右、y 向下、z 向前，深度单位为米。Δ 定义为预测减 B 手选候选。重新计算与历史静态投影坐标的最大差为 {d["original_polygon_max_point_difference_px"]:.5f} px。角点是手工复核候选，未取得人工轮廓 GT。

{table}

## 分辨误差源的证据

- **内参与映射。** 三组记录的矫正 K 完全相同。实际计算始终使用矫正域 K。故意给 B 预测改用 640×480 原域 K 会平移投影约 {br["wrong_raw_K_destination_only_discrete_shift"]:.2f} px，并使残差看起来变小。该分支混用了像素域，结果作废。原生深度以记录 SDK 外参变换到彩色光学轴后重拟合，四点最多与基线相差 {br["native_source_plane"]:.2f} px。换历史 processed 深度最多 {br["processed_source_plane"]:.2f} px。软件使角点落在一致的栅格，不提供独立的 D405 内参和 RGB-D 物理配准精度。
- **深度边缘和尺寸。** 切换 A 顶面 ROI 腐蚀量 0–16 px，四点最大变动 {max(v for k,v in br.items() if k.startswith("source_erosion_")):.2f} px。假设 A 深度尺度变化 ±1%，最大位移约 {max(br["synthetic_source_axial_scale_0.99"],br["synthetic_source_axial_scale_1.01"]):.2f} px。该扰动没有独立实测依据。独立角点 ±3 px 的有界条件扰动也未消除前两角点的大误差。CARTON-01 原生和矫正尺寸中位数由本轮重算复现。
- **可见边界和角点对应。** 同一包装可见面内提取双向筛选的 SIFT 特征，按 10 px 空间格留出 {fore["held_out_total"]} 个匹配后，用其余匹配 RANSAC 拟合二维单应性。留出残差中位数 {h[1]:.2f} px，最大 {h[2]:.2f} px。使用记录 TF 加 A 平面直接投影同批特征，中位数 {rec[1]:.2f} px，Δy 中位数 {fore["recorded_tf_fitted_source_plane"]["median_delta_xy_px"][1]:+.2f} px。将 A 的四个轮廓候选经特征单应性外推到 B，和 B 手选候选相比 Δy 中位数 {choose[1]:+.2f} px。记录 TF 投影与该外推相比 Δy 中位数 {remaining[1]:+.2f} px。原角点误差主要来自这两个视点使用的可见边界位置或物理角点定义不一致，无法仅用相机位移统一解释。按 A 同一轮廓定义与 B 实测深度面求交，B 首帧短边从 {b0:.2f} 变为 {b1:.2f} mm，该结果依赖边界外推。它提供短边差异的敏感性证据，不能认定 B 或 A 任一宽度为真实值。
- **手眼与场景位姿。** 共同印刷面的实际投影仍有数像素差异。包外桌面候选的 {context["held_out_total"]} 个留出匹配在二维拟合中的中位误差为 {context["homography"]["norm_min_median_max_px"][1]:.2f} px，重复纹理和局部遮挡使其无法提供可靠独立世界参照。同源运动学的一致性只检查方向与程序链。手眼误差、深度系统偏差、跨 burst 物体微动与包装非平整之间仍不可识别。平面几何与二维映射无法给出完整 6D 物体姿态。

几何分析不使用 YOLO 结果。B 图像中有可匹配的印刷内部和可拟合的深度面。0/10 语义检出属于冻结预测器在该条件下的实际输出，几何可观测性仍存在。相关深度、匹配点、计算参数、留出标记逐条保存在 results/cross_view 与 results/reprojection。
"""
    path.open("x").write(text)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,required=True)
    parser.add_argument("--prior",type=Path,required=True)
    opts=parser.parse_args()
    main(opts.root.resolve(strict=True),opts.prior.resolve(strict=True))

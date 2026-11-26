"""Private, read-only diagnosis of a recorded virtual sensor's CAD occlusion.

No mj_step, model edits, algorithm inputs or display publication. All mesh IDs,
triangle hits and object labels in this report are private diagnostic evidence.
"""
import argparse
import json
import os
from pathlib import Path

from .evidence import reference, write_new


def triangle_hits(np, triangles, origin, direction):
    """Independent, two-sided Moller-Trumbore ray/triangle intersections."""
    e1, e2 = triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
    p = np.cross(direction, e2)
    det = np.einsum('ij,ij->i', e1, p)
    usable = np.abs(det) > 1e-14
    inv = np.zeros_like(det)
    inv[usable] = 1. / det[usable]
    offset = origin - triangles[:, 0]
    u = np.einsum('ij,ij->i', offset, p) * inv
    q = np.cross(offset, e1)
    v = q @ direction * inv
    distance = np.einsum('ij,ij->i', e2, q) * inv
    selected = np.flatnonzero(usable & (u >= -1e-9) & (v >= -1e-9)
                             & (u + v <= 1 + 1e-9) & (distance > 1e-8))
    selected = selected[np.argsort(distance[selected])]
    return [(int(i), float(distance[i]), bool(det[i] > 0)) for i in selected]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sensor-run', type=Path, required=True)
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel-isolated diagnostic required')
    from .virtual_rgbd import graphics
    mj = graphics()
    import numpy as np
    import cv2
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    source = args.sensor_run.resolve(strict=True)
    manifest = json.loads((source / 'scene/manifest.json').read_bytes())
    for name, expected in manifest['files'].items():
        if reference(source / 'scene' / name)['sha256'] != expected:
            raise ValueError('recorded scene changed: ' + name)
    model = mj.MjModel.from_xml_path(str(source / 'scene/model.xml'))
    data = mj.MjData(model)
    state = json.loads((source / 'latest.json').read_bytes())
    if state['run_id'] != manifest['run_id']:
        raise ValueError('recorded state identity mismatch')
    mj.mj_setState(model, data, np.array(state['state']), manifest['state_spec'])
    mj.mj_forward(model, data)
    before = np.array(state['state'])
    forwarded = np.empty(len(before))
    mj.mj_getState(model, data, forwarded, manifest['state_spec'])
    # mj_forward reconstructs rendering transforms and also updates solver
    # warmstart storage. Restore the recorded integration state before the
    # read-only render; retain the computed transforms and report the change.
    mj.mj_setState(model, data, before, manifest['state_spec'])
    packet = json.loads((source / 'public_sensor/sensor.json').read_bytes())
    with np.load(source / 'public_sensor/sensor.npz') as a:
        pose = a['T_base_camera_link'].copy()
    camera = packet['camera']
    depth = np.load(source / 'depth_m.npy')
    body = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, 'Link6')
    geoms = [g for g in range(model.ngeom) if model.geom_bodyid[g] == body
             and model.geom_type[g] == mj.mjtGeom.mjGEOM_MESH]
    # Audit one original mesh, not both identical visual/collision instances.
    geom = geoms[0]
    mesh = int(model.geom_dataid[geom])
    start = int(model.mesh_vertadr[mesh])
    verts = model.mesh_vert[start:start + model.mesh_vertnum[mesh]].astype(float)
    start = int(model.mesh_faceadr[mesh])
    faces = model.mesh_face[start:start + model.mesh_facenum[mesh]]
    world = verts @ data.geom_xmat[geom].reshape(3, 3).T + data.geom_xpos[geom]
    triangles = world[faces]
    near = float(model.vis.map.znear * model.stat.extent)
    pixels = [(round(camera['cx']), round(camera['cy'])), (24, 24), (342, 212),
              (24, 447), (607, 24), (607, 447), (130, 300), (500, 300)]
    rows = []
    for u, v in pixels:
        ray = pose[:3, :3] @ np.array([1., -(u-camera['cx'])/camera['fx'],
                                     -(v-camera['cy'])/camera['fy']])
        factor = float(np.linalg.norm(ray))
        ray /= factor
        hits = triangle_hits(np, triangles, pose[:3, 3], ray)
        kept = []
        for face, distance, front in hits:
            axial = distance / factor
            if kept and abs(kept[-1]['axial_depth_m'] - axial) < 1e-7:
                continue
            point = pose[:3, 3] + ray * distance
            local = data.xmat[body].reshape(3, 3).T @ (point - data.xpos[body])
            kept.append(dict(triangle_index=face, axial_depth_m=axial,
                             front_facing=front, point_in_Link6_m=local.tolist(),
                             clipped_by_renderer=axial < near))
        rows.append(dict(pixel_uv=[u, v], rendered_depth_m=float(depth[v, u]),
                         forward_mesh_intersections=kept))
    # Private segmentation identifies visible robot surfaces, never target masks
    # supplied to the unknown-object algorithm.
    with mj.Renderer(model, camera['height'], camera['width']) as renderer:
        renderer.update_scene(data, camera='unknown_rgbd')
        renderer.enable_segmentation_rendering()
        segmentation = renderer.render().copy()
        renderer.disable_segmentation_rendering()
        mask = (segmentation[:, :, 1] == mj.mjtObj.mjOBJ_GEOM)
        visible = {}
        for g in np.unique(segmentation[:, :, 0][mask]):
            name = mj.mj_id2name(model, mj.mjtObj.mjOBJ_BODY, int(model.geom_bodyid[g]))
            visible[name] = visible.get(name, 0) + int(np.sum(mask & (segmentation[:, :, 0] == g)))
        cam = mj.MjvCamera()
        cam.type = mj.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = data.xpos[body]
        cam.distance, cam.azimuth, cam.elevation = .35, 135., -20.
        renderer.update_scene(data, camera=cam)
        cv2.imwrite(str(output / 'wrist_external_view.png'), renderer.render()[:, :, ::-1])
    after = np.empty(len(before))
    mj.mj_getState(model, data, after, manifest['state_spec'])
    if not np.array_equal(before, after):
        raise ValueError('read-only camera diagnostic changed recorded integration state')
    result = dict(schema=1, kind='read_only_mesh_optics_diagnostic',
                  source_run_id=state['run_id'], source_manifest=reference(source / 'scene/manifest.json'),
                  source_state=reference(source / 'latest.json'), near_clip_m=near,
                  mesh_triangles=len(faces), samples=rows, visible_pixel_counts_by_body=visible,
                  image_pixels=camera['width']*camera['height'],
                  real_mj_step_calls=0, model_modified=False, state_modified=False,
                  forward_cache_changed_then_restored_indices=np.flatnonzero(forwarded != before).tolist(),
                  delivered_to_algorithm=False, full_task_end_to_end=False,
                  conclusion='Recorded optical origin has forward intersections with original Link6 mesh; optical validity is unresolved.')
    write_new(output / 'results.json', result)
    (output / 'events.jsonl').write_text(json.dumps(dict(event='read_only_camera_mesh_audit',
                                                       source_run_id=state['run_id'])) + '\n')
    (output / 'trajectory.jsonl').write_text('')
    (output / 'analysis_summary.md').write_text(
        '仅复用已有真实 mj_step 末状态，独立三角面求交及原模型渲染。新增物理步数为 0；未改模型、未启动算法。\n\n'
        + json.dumps({k:v for k,v in result.items() if k != 'samples'}, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(dict(visible_pixel_counts_by_body=visible,
                          center_ray=rows[0], real_mj_step_calls=0)), flush=True)


if __name__ == '__main__':
    main()

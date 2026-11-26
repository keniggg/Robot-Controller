"""Read-only material-point geometry. Measures sampled displacement, never integrates."""
import hashlib
import struct

import numpy as np


def state_digest(values):
    return hashlib.sha256(struct.pack("<8d", *values)).hexdigest()


class MaterialSurface:
    """Triangulated material surface expressed in *compiled geom* coordinates (metres)."""

    def __init__(self, vertices, label="Link8"):
        vertices = np.asarray(vertices, dtype=np.float64)
        if vertices.ndim != 2 or vertices.shape[1] != 3 or not len(vertices) or not np.isfinite(vertices).all():
            raise ValueError("missing finite mesh vertices")
        self.vertices = vertices.copy()
        self.vertices.flags.writeable = False
        self.label = label
        self.hash = hashlib.sha256(self.vertices.astype("<f8").tobytes()).hexdigest()

    def displacement(self, start, state):
        # For affine rigid transforms the norm of displacement is convex on each face.
        # The maximum over all triangular faces is attained at a material vertex.
        delta_r = np.asarray(state["rotation"]) - np.asarray(start["rotation"])
        delta_t = np.asarray(state["translation_m"]) - np.asarray(start["translation_m"])
        moved = np.linalg.norm(self.vertices @ delta_r.T + delta_t, axis=1)
        i = int(np.argmax(moved))
        return float(moved[i]), i


class ModelGeometry:
    """Bind to independently loaded zero-motion MjModel. Read only synchronized MjData."""

    def __init__(self, mj, model, model_hash, scene_hash):
        self.mj, self.model = mj, model
        self.model_hash, self.scene_hash = model_hash, scene_hash
        body = lambda n: mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, n)
        self.ee, finger = body("Link6"), body("Link8")
        mesh = mj.mj_name2id(model, mj.mjtObj.mjOBJ_MESH, "Link8")
        if min(self.ee, finger, mesh) < 0:
            raise ValueError("missing original body or mesh")
        geoms = [g for g in range(model.ngeom) if model.geom_bodyid[g] == finger
                 and model.geom_type[g] == mj.mjtGeom.mjGEOM_MESH and model.geom_dataid[g] == mesh
                 and (model.geom_contype[g] or model.geom_conaffinity[g])]
        if len(geoms) != 1:
            raise ValueError("ambiguous Link8 collision mesh")
        self.geom = geoms[0]
        off, n = int(model.mesh_vertadr[mesh]), int(model.mesh_vertnum[mesh])
        foff, nf = int(model.mesh_faceadr[mesh]), int(model.mesh_facenum[mesh])
        indices = np.unique(model.mesh_face[foff:foff+nf].ravel())
        if not len(indices) or min(indices) < 0 or max(indices) >= n:
            raise ValueError("invalid triangle index")
        self.vertex_ids = indices
        self.surface = MaterialSurface(model.mesh_vert[off:off+n][indices])
        names = ["Joint"+str(i) for i in range(1,7)] + ["left_finger","right_finger"]
        joints = [mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, n) for n in names]
        if min(joints) < 0:
            raise ValueError("missing original articulated joints")
        self.qadr = model.jnt_qposadr[joints]

    def read(self, data, source_step, clearance=None):
        return dict(source_step=source_step, model_hash=self.model_hash, scene_hash=self.scene_hash,
                    q8_sha256=state_digest(data.qpos[self.qadr]), mesh_hash=self.surface.hash,
                    ee_point="Link6 body origin", ee_world_m=data.xpos[self.ee].tolist(),
                    translation_m=data.geom_xpos[self.geom].tolist(),
                    rotation=data.geom_xmat[self.geom].reshape(3,3).tolist(), clearance=clearance)


def validate_geometry(g, step, ids, q8, surface, clearance_set_hash=None):
    if not isinstance(g, dict) or surface is None or g["mesh_hash"] != surface.hash:
        raise ValueError("unbound surface")
    if g["source_step"] != step or g["q8_sha256"] != state_digest(q8):
        raise ValueError("asynchronous geometry state")
    if any(g[key] != ids[key] for key in ("model_hash","scene_hash")):
        raise ValueError("geometry identity mismatch")
    for k in ("translation_m","ee_world_m"):
        a = np.asarray(g[k], dtype=float)
        if a.shape != (3,) or not np.isfinite(a).all():
            raise ValueError("bad position")
    r = np.asarray(g["rotation"], dtype=float)
    if r.shape != (3,3) or not np.isfinite(r).all() or not np.allclose(r.T@r,np.eye(3),rtol=0,atol=1e-9) or abs(np.linalg.det(r)-1)>1e-9:
        raise ValueError("bad rotation")
    if g["ee_point"] != "Link6 body origin":
        raise ValueError("unbound end effector point")
    c = g.get("clearance")
    if c is not None:
        if any(c.get(k)!=g[k] for k in ("source_step","q8_sha256","model_hash","scene_hash")):
            raise ValueError("unbound clearance query")
        if c.get("full_coverage") and (not clearance_set_hash or c.get("required_set_sha256")!=clearance_set_hash):
            raise ValueError("clearance scope not independently bound")
        if not isinstance(c.get("full_coverage"),bool) or not isinstance(c.get("required_set_sha256"),str):
            raise ValueError("missing collision scope")
        if len(c["required_set_sha256"]) != 64 or any(x not in "0123456789abcdef" for x in c["required_set_sha256"]):
            raise ValueError("invalid collision scope digest")
        if not np.isfinite(c["minimum_m"]) or len(c["pair"]) != 2 or any(not isinstance(x,str) or not x for x in c["pair"]):
            raise ValueError("bad collision result")

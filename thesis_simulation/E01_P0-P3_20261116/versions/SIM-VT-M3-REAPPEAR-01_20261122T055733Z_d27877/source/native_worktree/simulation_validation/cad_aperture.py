"""Exact CAD support projections with an audited prismatic-chain cache.

No convex approximation or reduced mesh is used. If any finger-to-palm joint
rotates, the original full-vertex computation remains the fallback.
"""
class CadAperture:
    def __init__(self, mj, np, model, palm, fingers, meshes, data):
        self.np, self.palm, self.meshes = np, palm, meshes
        if len(fingers) != 2 or len(meshes) != 2 or not all(meshes):
            raise ValueError('two nonempty original finger mesh sets required')
        self.cached = True
        for finger, pieces in zip(fingers, meshes):
            if any(int(model.geom_bodyid[g]) != finger for g, vertices in pieces):
                raise ValueError('mesh must belong to its audited finger body')
            body = finger
            while body != palm:
                if body == 0 or int(model.body_mocapid[body]) >= 0:
                    self.cached = False
                    break
                first, count = int(model.body_jntadr[body]), int(model.body_jntnum[body])
                if any(int(model.jnt_type[j]) != int(mj.mjtJoint.mjJNT_SLIDE)
                       for j in range(first, first+count)):
                    self.cached = False
                    break
                body = int(model.body_parentid[body])
        self.intervals = []
        if self.cached:
            axis = data.xmat[palm].reshape(3, 3)[:, 1]
            for pieces in meshes:
                intervals = []
                for geom, vertices in pieces:
                    projection = vertices @ (data.geom_xmat[geom].reshape(3, 3).T @ axis)
                    intervals.append((geom, float(projection.min()), float(projection.max())))
                self.intervals.append(intervals)

    def original(self, data):
        np = self.np
        axis = data.xmat[self.palm].reshape(3, 3)[:, 1]
        projections = [np.concatenate([(vertices @ data.geom_xmat[g].reshape(3, 3).T
                                       + data.geom_xpos[g]) @ axis for g, vertices in pieces])
                       for pieces in self.meshes]
        return float(projections[0].min()-projections[1].max())

    def measure(self, data):
        if not self.cached:
            return self.original(data)
        axis = data.xmat[self.palm].reshape(3, 3)[:, 1]
        left = min(lo + float(data.geom_xpos[g] @ axis) for g, lo, hi in self.intervals[0])
        right = max(hi + float(data.geom_xpos[g] @ axis) for g, lo, hi in self.intervals[1])
        return left-right

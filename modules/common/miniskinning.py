import Sofa
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R

IDENTITY = [0., 0., 0., 0., 0., 0., 1.]


class SplatAssignment(Sofa.Core.Controller):

    def __init__(self, cloud, frames, anchors=None, maxDistance=None, neighbors=10, *args, **kwargs):
        kwargs.setdefault('name', 'SplatAssignment')
        Sofa.Core.Controller.__init__(self, *args, **kwargs)
        self.cloud = cloud
        self.frames = frames if callable(frames) else (lambda: frames.value)
        self.anchors = anchors
        self.maxDistance = maxDistance
        self.neighbors = neighbors
        self.rest = {}
        self.addData(name='idx', type='vector<int>', value=[0] * len(cloud.container.positions.value),
                     help='Indice du repère de chaque splat', group='Skinning')
        self.ready = False
        self.setup()

    def currentFrames(self):
        f = np.asarray(self.frames(), dtype=float)
        if f.shape[1] == 3:
            f = np.hstack([f, self.localRotations(f)])
        if self.maxDistance is not None:
            f = np.vstack([f, IDENTITY])
        return f

    def localRotations(self, pos): #Barycentre mapping
        if self.neighbors < 3: # pas de rotation
            return np.tile(IDENTITY[3:], (len(pos), 1))
        if not self.rest: # position de repos et voisins de chaque point
            self.rest['pos'] = pos.copy()
            self.rest['neighbors'] = cKDTree(pos).query(pos, k=min(self.neighbors + 1, len(pos)))[1]

        # centrés sur leur moyenne du voisinage
        P0, P = self.rest['pos'][self.rest['neighbors']], pos[self.rest['neighbors']]
        P0 -= P0.mean(1, keepdims=True)
        P -= P.mean(1, keepdims=True)

        # rotation qui amène au mieux P0 sur P
        U, _, Vt = np.linalg.svd(P0.transpose(0, 2, 1) @ P)
        # évite une symétrie à la place d'une rotation
        U[:, :, 2] *= np.linalg.det(U @ Vt)[:, None]
        return R.from_matrix(U @ Vt).inv().as_quat()

    def closestAnchor(self, splats, frames):
        if self.anchors is None:
            robotFrames = frames if self.maxDistance is None else frames[:-1]
            dist, idx = cKDTree(robotFrames[:, :3]).query(splats, k=1)
            return idx, dist

        if all(t is not None and len(t) for _, t, _ in self.anchors):
            scene = o3d.t.geometry.RaycastingScene()
            owner = {}
            for v, t, index in self.anchors:
                gid = scene.add_triangles(o3d.core.Tensor(np.asarray(v, dtype=np.float32)),
                                          o3d.core.Tensor(np.asarray(t, dtype=np.uint32)))
                owner[gid] = index
            res = scene.compute_closest_points(o3d.core.Tensor(splats.astype(np.float32)))
            lookup = np.zeros(max(owner) + 1, dtype=int)
            for gid, index in owner.items():
                lookup[gid] = index
            dist = np.linalg.norm(res['points'].numpy() - splats, axis=1)
            return lookup[res['geometry_ids'].numpy()], dist

        pts = np.vstack([np.asarray(v, dtype=float) for v, _, _ in self.anchors])
        owner = np.concatenate([[index] * len(v) for v, _, index in self.anchors])
        dist, nearest = cKDTree(pts).query(splats, k=1)
        return owner[nearest], dist

    def setup(self):
        if self.ready or not self.cloud.getRoot().isInitialized():
            return
        self.ready = True
        frames = self.currentFrames()
        splats = np.asarray(self.cloud.container.positions.value, dtype=float)
        idx, dist = self.closestAnchor(splats, frames)
        if self.maxDistance is not None:
            idx = np.where(dist > self.maxDistance, len(frames) - 1, idx)
            Sofa.msg_info(self, f"{(dist <= self.maxDistance).sum()} / {len(splats)} splats rattachés au robot")

        visual = self.cloud.visual
        visual.initFrames.value = frames
        visual.frames.value = frames
        with self.idx.writeableArray() as w:
            w[:] = idx
        visual.frameIndices.value = self.idx.value

    def onSimulationInitDoneEvent(self, event):
        self.setup()

    def onAnimateEndEvent(self, event):
        self.setup()
        self.cloud.visual.frames.value = self.currentFrames()

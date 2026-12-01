"""Search and score distinct poses in the immutable map."""
import hashlib
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def xyz_pcd(path):
    header, marker, body = Path(path).read_bytes().partition(b'DATA binary\n')
    fields = next((line.split()[1:] for line in header.splitlines() if line.startswith(b'FIELDS ')), [])
    if not marker or fields not in ([b'x', b'y', b'z'], [b'x', b'y', b'z', b'intensity']):
        raise ValueError('expected_binary_xyz_pcd')
    return np.frombuffer(body, dtype='<f4').reshape(-1, len(fields))[:, :3]


def voxel_points(points, size, limit):
    if not len(points):
        return points
    cells = np.floor(points / size).astype(np.int32)
    origin = cells.min(axis=0).astype(np.int64)
    dims = cells.max(axis=0).astype(np.int64) - origin + 1
    if math.prod(map(int, dims)) <= np.iinfo(np.int64).max:
        xyz = cells.astype(np.int64) - origin
        keys = (xyz[:, 0] * dims[1] + xyz[:, 1]) * dims[2] + xyz[:, 2]
        _, first = np.unique(keys, return_index=True)
    else:
        _, first = np.unique(cells, axis=0, return_index=True)
    return points[np.sort(first)[::max(1, math.ceil(len(first) / limit))]]


def rotate_yaw(pose, angle):
    out = pose.copy()
    out[:3, :3] = Rotation.from_euler('z', angle, degrees=True).as_matrix() @ pose[:3, :3]
    return out


def pose_separated(a, b, distance=.75, angle=12.):
    return (np.linalg.norm(a[:3, 3] - b[:3, 3]) >= distance or
            np.trace(a[:3, :3].T @ b[:3, :3]) <= 1 + 2 * math.cos(math.radians(angle)))


class CoarseDistance:
    """Bounded voxel distance lookup for ranking only."""
    cell = .20
    cutoff = .42

    def __init__(self, target):
        self.origin = np.floor(target.min(axis=0)/self.cell).astype(np.int32)-2
        high = np.ceil(target.max(axis=0)/self.cell).astype(np.int32)+2
        self.shape = high-self.origin+1
        if math.prod(self.shape) > 24_000_000:
            raise ValueError('prior_too_large_for_coarse_distance_grid')
        empty = np.ones(tuple(self.shape), dtype=bool)
        coords = np.rint(target/self.cell).astype(np.int32)-self.origin
        empty[tuple(coords.T)] = False
        del coords
        distance = distance_transform_edt(empty)
        distance *= self.cell
        np.minimum(distance, self.cutoff, out=distance)
        distance *= 255/self.cutoff
        self.distance = distance.astype(np.uint8)

    def query(self, xyz):
        indices = np.rint(xyz/self.cell).astype(np.int32)-self.origin
        inside = np.all((indices >= 0) & (indices < self.shape), axis=-1)
        cost = np.full(inside.shape, self.cutoff, dtype=np.float32)
        cost[inside] = self.distance[tuple(indices[inside].T)] * np.float32(self.cutoff/255)
        return cost


class PlaceEvidence:
    """The search uses only prior poses and current observations.

    A deterministic raw-index split keeps scoring points out of coarse search
    and the GICP worker. It is a same-scan check, with correlated returns.
    """
    def __init__(self, map_path, sha, trajectory_path, trajectory_sha, imu_lidar):
        for path, expected in ((map_path, sha), (trajectory_path, trajectory_sha)):
            if hashlib.sha256(Path(path).read_bytes()).hexdigest() != expected:
                raise ValueError('place_index_input_checksum_mismatch')
        target = xyz_pcd(map_path)
        self.tree = cKDTree(target)
        self.coarse = CoarseDistance(target)
        trajectory = np.loadtxt(trajectory_path, ndmin=2)
        if trajectory.shape[1] != 8 or not np.isfinite(trajectory).all() or not len(trajectory):
            raise ValueError('invalid_prior_trajectory')
        poses = np.repeat(np.eye(4)[None], len(trajectory), axis=0)
        poses[:, :3, 3] = trajectory[:, 1:4]
        poses[:, :3, :3] = Rotation.from_quat(trajectory[:, 4:8]).as_matrix()
        poses = poses @ imu_lidar
        cells = np.floor(poses[:, :3, 3] / .85).astype(int)
        _, rows = np.unique(cells, axis=0, return_index=True)
        self.route = poses[np.sort(rows)]
        yaws = np.degrees(np.arctan2(self.route[:, 1, 0], self.route[:, 0, 0]))
        self.route_yaws = np.concatenate((yaws, yaws + 180., yaws + 90., yaws - 90.))
        self.route_xyz = np.tile(self.route[:, :3, 3], (4, 1))

    @staticmethod
    def split(points):
        held = np.arange(len(points)) % 5 == 0
        ranges = np.linalg.norm(points, axis=1)
        bounded = (ranges > .5) & (ranges < 11.)
        return points[~held], voxel_points(points[held & bounded], .18, 420)

    def scores(self, poses, points, coarse=False):
        poses = np.asarray(poses)
        if len(points) < 50:
            return np.full((len(poses), 2), [0.42, 0.])
        batches = []
        for offset in range(0, len(poses), 64):
            chunk = poses[offset:offset + 64]
            xyz = np.einsum('pj,nij->npi', points, chunk[:, :3, :3]) + chunk[:, None, :3, 3]
            d = self.coarse.query(xyz) if coarse else self.tree.query(xyz, distance_upper_bound=.42)[0]
            batches.append(np.column_stack((np.minimum(.42, d).mean(axis=1), (d < .20).mean(axis=1))))
        return np.vstack(batches)

    def seeds(self, predicted, train, global_search):
        starts = list(predicted.values())
        base = starts[0]
        points = train[::max(1, len(train) // 900)]
        r = np.linalg.norm(points, axis=1)
        points = voxel_points(points[(r > .5) & (r < 11.)], .25, 110)
        if len(points) < 50:
            return starts[:2]
        offsets = np.array([(x, y, z) for x in (-.8, -.4, 0., .4, .8)
                            for y in (-.8, -.4, 0., .4, .8) for z in (-.35, 0., .35)])
        near = np.repeat(base[None], len(offsets), axis=0)
        near[:, :3, 3] += offsets
        near = np.vstack((starts, near))
        if global_search:
            yaw = math.degrees(math.atan2(base[1, 0], base[0, 0]))
            tilt = rotate_yaw(base, -yaw)[:3, :3]
            route = np.repeat(base[None], len(self.route_xyz), axis=0)
            route[:, :3, 3] = self.route_xyz
            route[:, :3, :3] = Rotation.from_euler('z', self.route_yaws, degrees=True).as_matrix() @ tilt
            route_cost = self.scores(route, points[::2], coarse=True)[:, 0]
            diverse = []
            for i in np.argsort(route_cost, kind='stable'):
                if all(pose_separated(route[i], other, 2., 25.) for other in diverse):
                    diverse.append(route[i])
                if len(diverse) == 6:
                    break
            wiggle = np.array([(x, y, z) for x in (-.30, 0., .30)
                               for y in (-.30, 0., .30) for z in (-.25, 0., .25)])
            extra = []
            for seed in diverse:
                for heading in (-8., 0., 8.):
                    row = np.repeat(rotate_yaw(seed, heading)[None], len(wiggle), axis=0)
                    row[:, :3, 3] += wiggle
                    extra.extend(row)
            near = np.vstack((near, extra)) if extra else near
        cost = self.scores(near, points, coarse=True)[:, 0]
        selected = [] if global_search else [base]
        for i in np.argsort(cost, kind='stable'):
            if all(pose_separated(near[i], other, .65, 10.) for other in selected):
                selected.append(near[i])
            if len(selected) == 3:
                break
        return selected

    def verify(self, held, pose, peers, axis_deg, tracking_seed=None):
        axes = np.r_[np.cos(np.radians(axis_deg)), np.sin(np.radians(axis_deg)), 0.]
        shifts = np.array([-.5, .5, -1., 1., -2., 2., -4., 4., -8., 8., -16., 16.])
        offsets = np.repeat(pose[None], len(shifts), axis=0)
        offsets[:, :3, 3] += shifts[:, None] * axes
        compared = [peer for peer in peers if pose_separated(peer, pose)]
        scores = self.scores([pose, *offsets, *compared], held)
        cost, hit = scores[0]
        long = scores[1:1 + len(shifts), 0]
        evidence = dict(held_count=len(held), held_cost_m=float(cost), held_hit20=float(hit),
                        held_near_along_margin_m=float(min(long[:2]) - cost),
                        held_along_margin_m=float(min(long) - cost),
                        held_peer_margin_m=float(min(scores[1 + len(shifts):, 0]) - cost) if compared else None,
                        held_along_best_shift_m=float(shifts[np.argmin(long)]))
        if tracking_seed is not None:
            projected = pose.copy()
            projected[:3, 3] -= ((pose[:3, 3]-tracking_seed[:3, 3]) @ axes) * axes
            cost, hit = self.scores([projected], held)[0]
            evidence.update(projected_cost_m=float(cost), projected_hit20=float(hit))
        return evidence

    def guard(self, points, pose):
        r = np.linalg.norm(points, axis=1)
        sample = voxel_points(points[(r > .5) & (r < 10.)][::9], .22, 180)
        offsets = np.vstack((np.zeros(3), .23*np.eye(3), -.23*np.eye(3)))
        poses = np.repeat(pose[None], len(offsets), axis=0)
        poses[:, :3, 3] += offsets
        scores = self.scores([*poses, rotate_yaw(pose, -4.), rotate_yaw(pose, 4.)], sample)
        return len(sample), float(scores[0, 0]), float(scores[0, 1]), float(scores[1:, 0].min())

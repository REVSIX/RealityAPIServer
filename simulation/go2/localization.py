"""Known-map lidar localization for the simulated ROS vehicle."""
from itertools import product
import math
from time import monotonic

import numpy as np

from common.transform2 import make_transform2
from map.algorithms.branch_and_bound import BranchAndBound
from map.occupancy import OccupancyGrid
from map.room import Room
from map.wallgrid import WallGrid
from realityapi_pb2 import Vector3

from .physics import LAYOUT


def rotate(points, angle):
    c, s = math.cos(angle), math.sin(angle)
    return points @ np.array([[c, s], [-s, c]])


class ScanEstimator:
    def __init__(self, start, *, noise=0., dropout=0., latency=0., seed=7):
        self.pose = np.array([*start, 0.])
        self.velocity = np.zeros(3)
        self.grid = WallGrid(Room.from_json(LAYOUT, offset=Vector3()), resolution=0.045)
        self.mapping = OccupancyGrid(self.grid.room)
        self.next_map = 0.
        self.matcher = None
        self.last_fix = None
        self.noise, self.dropout, self.latency = noise, dropout, latency
        self.random = np.random.default_rng(seed)
        self.last_score = None
        self.pending = []
        self.recover = False

    def predict(self, body_velocity, turn, seconds):
        measured = np.array([*body_velocity[:2], turn])
        measured += self.random.normal(0., self.noise * 0.4, 3)
        self.velocity = 0.4 * measured + 0.6 * self.velocity
        self.pose[:2] += seconds * rotate(measured[:2], self.pose[2])
        self.pose[2] = math.remainder(self.pose[2] + seconds * measured[2], 2 * math.pi)

    def observe(self, points, truth, timestamp, stamp):
        if len(points) >= 10 and self.random.random() >= self.dropout:
            points = np.asarray(points)
            local = rotate(points[:, :2] - truth[:2], -truth[2])
            local += self.random.normal(0., self.noise, local.shape)
            self.pending.append((timestamp + self.latency, local, points[:, 2].copy(), self.pose.copy(), stamp))
        return self.deliver(timestamp)

    def deliver(self, timestamp):
        result = None
        while self.pending and self.pending[0][0] <= timestamp:
            _, local, heights, prior, stamp = self.pending.pop(0)
            pose = self.pose if self.recover else prior
            sample = local[::max(1, len(local) // 100)]
            fix = self.refine(sample, pose)
            if fix is None:
                continue
            correction = fix - pose
            if self.recover:
                self.pose = fix
            else:
                correction[:2] = np.clip(correction[:2], -0.045, 0.045)
                correction[2] = np.clip(correction[2], -0.022, 0.022)
                self.pose += 0.75 * correction
            self.last_fix = monotonic()
            self.recover = False
            cloud = [(*xy, h) for xy, h in zip(rotate(local, fix[2]) + fix[:2], heights)]
            result = cloud, stamp
            if timestamp >= self.next_map:
                self.mapping.update(make_transform2(*fix), np.array(cloud)[::3, :2])
                self.next_map = timestamp + 0.7
        return result

    def refine(self, scan, prior):
        center = np.array(prior, copy=True)
        if self.recover:
            if self.matcher is None:
                self.matcher = BranchAndBound(self.grid)
            match = self.matcher.search(scan, make_transform2(*center), 1.25, 0.45, 0.18)
            if match is None:
                return None
            pose, _ = match
            center = np.array([pose.position.x, pose.position.y, pose.rotation])
        for xy_step, yaw_step in ((0.055, 0.033), (0.023, 0.012)):
            offsets = np.array(list(product(range(-2, 3), repeat=3))) * (xy_step, xy_step, yaw_step)
            candidates = center + offsets
            angles = candidates[:, 2, None]
            x, y = scan.T
            cloud = np.stack((x * np.cos(angles) - y * np.sin(angles),
                              x * np.sin(angles) + y * np.cos(angles)), axis=-1)
            cloud += candidates[:, None, :2]
            distances = self.grid.distance_at(cloud.reshape(-1, 2)).reshape(len(candidates), -1)
            costs = np.minimum(distances, 0.40).mean(axis=1)
            # Resolve cell-size ties in favor of the odometry prior.
            best = np.argmin(costs + 0.012 * np.linalg.norm(offsets, axis=1))
            center = candidates[best]
            self.last_score = float(costs[best])
        return center if self.last_score < 0.16 else None

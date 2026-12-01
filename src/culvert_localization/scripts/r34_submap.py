"""Bounded, causal local geometry in the LiDAR frame of the submitted pair."""
from collections import deque

import numpy as np
from scipy.spatial import cKDTree

from localization_state import NS, delta
from place_evidence import voxel_points


class ScanWindow:
    def __init__(self, seconds):
        self.horizon = round(seconds*NS)
        self.extended = 2*NS
        self.frames = deque(maxlen=36)

    def clear(self):
        self.frames.clear()

    def add(self, stamp, pose, points, chain):
        if self.frames and (chain != self.frames[-1][3] or stamp <= self.frames[-1][0]):
            self.clear()
        # Keep the publisher's point order for the existing raw-index holdout.
        points = points[::max(1, (len(points)+11999)//12000)]
        self.frames.append((stamp, pose, points, chain))
        while stamp-self.frames[0][0] > self.extended:
            self.frames.popleft()

    def history(self, stamp, chain, extended=False):
        horizon = self.extended if extended else self.horizon
        return tuple((t, pose, points) for t, pose, points, c in self.frames
                     if c == chain and 0 < stamp-t <= horizon)


def _bounded(points):
    squared = np.einsum('ij,ij->i', points, points)
    return points[(squared > .25) & (squared < 121.)]


def _span(points):
    return np.ptp(points, axis=0).round(3).tolist() if len(points) else [0., 0., 0.]


def build_submap(history, stamp, local, current):
    """Use past scans for fitting. The entire current scan is held out."""
    quality = dict(quality='insufficient_history', fit_stamps_ns=[], confirmation_stamp_ns=stamp)
    current = _bounded(current)
    held = voxel_points(current, .18, 420)
    if len(held) < 50:
        quality['quality'] = 'insufficient_current_geometry'
        return None, held, quality
    ref = np.linalg.inv(local)
    previous = local
    # Compare adjacent fitting views. The current scan has no role in selecting
    # the fitting points or proposing the initial map poses.
    later = None
    groups, holdouts, overlaps, stamps = [], [], [], []
    for t, pose, raw in reversed(history):
        if t >= stamp:
            continue
        travel, rotation = delta(previous, pose)
        if groups and travel < .23 and rotation < 6.:
            continue
        baseline, heading = delta(local, pose)
        if baseline > 2.8 or heading > 36.:
            break
        to_ref = ref @ pose
        held_mask = np.arange(len(raw)) % 5 == 0
        training_points = raw[~held_mask]
        view = _bounded(training_points[::4]) @ to_ref[:3, :3].T + to_ref[:3, 3]
        view = voxel_points(view, .22, 1500)
        if len(view) < 80:
            continue
        if later is not None:
            nearest = cKDTree(later).query(view, distance_upper_bound=.30)[0]
            overlap = float(np.mean(nearest < .30))
            if overlap < .43 or np.median(nearest[np.isfinite(nearest)]) > .19:
                quality['quality'] = 'inconsistent_history'
                break
            overlaps.append(overlap)
        audit = _bounded(raw[held_mask])
        train = _bounded(training_points)
        groups.append(train @ to_ref[:3, :3].T + to_ref[:3, 3])
        holdouts.append(audit @ to_ref[:3, :3].T + to_ref[:3, 3])
        stamps.append(t)
        later, previous = view, pose
        if len(groups) == 4:
            break
    if len(groups) < 2:
        return None, held, quality
    baseline, heading = delta(local, previous)
    train = voxel_points(np.vstack(groups), .15, 7500)
    audit = voxel_points(np.vstack(holdouts), .22, 450)
    if len(train) < 500 or len(audit) < 50 or (baseline < .28 and heading < 7.):
        return None, held, quality
    quality.update(quality='usable', fit_stamps_ns=stamps[::-1], fit_scans=len(stamps),
                   duration_s=(stamp-min(stamps))/NS, points=len(train), held_current=len(held),
                   held_history=len(audit), baseline_m=round(baseline, 3), sweep_deg=round(heading, 3),
                   min_overlap=round(min(overlaps), 3), span_m=_span(train),
                   current_span_m=_span(current))
    return (train, audit), held, quality

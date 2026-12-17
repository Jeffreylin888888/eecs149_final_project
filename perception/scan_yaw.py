"""Correct brief lost encoder rotation during the clockwise C270 sweep."""

import math
from collections import deque

import cv2
import numpy as np


def background_turn(before, after, focal):
    """Robust angular flow from widely distributed, bidirectionally tracked points."""
    pts = cv2.goodFeaturesToTrack(before, 128, 0.008, 12, blockSize=5)
    if pts is None or len(pts) < 12:
        return None
    opts = dict(winSize=(21, 21), maxLevel=3)
    next_pts, ok, err = cv2.calcOpticalFlowPyrLK(before, after, pts, None, **opts)
    back, reverse, _ = cv2.calcOpticalFlowPyrLK(after, before, next_pts, None, **opts)
    a, b = pts[:, 0], next_pts[:, 0]
    good = (
        (ok * reverse).ravel().astype(bool)
        & (err.ravel() < 23)
        & (np.linalg.norm(back[:, 0] - a, axis=1) < 1)
        & (abs(b[:, 1] - a[:, 1]) < 6)
    )
    if good.sum() < 12:
        return None
    a, b = a[good], b[good]
    cx = before.shape[1] / 2
    yaw = np.degrees(
        np.arctan((a[:, 0] - cx) / focal) - np.arctan((b[:, 0] - cx) / focal)
    )
    keep = abs(yaw - np.median(yaw)) < 0.42
    if (
        keep.sum() < max(12, 0.60 * len(a))
        or np.ptp(a[keep, 0]) < 0.32 * before.shape[1]
    ):
        return None
    return float(np.median(yaw[keep]))


class ScanYaw:
    """Use wheels normally. Bridge reverse or stalled readings with measured yaw."""

    def __init__(self, focal):
        self.focal = focal
        self.last = None
        self.offset = 0.0
        self.window = deque()
        self.source = "Wheels"

    def update(self, seq, stamp, raw, tags, encoder):
        if self.last and seq <= self.last[0]:
            return self.offset
        gray = (
            cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_2)
            if raw
            else None
        )
        bearings = {
            i: math.degrees(math.atan2(h["local"][1], h["local"][0]))
            for i, h in tags.items()
        }
        prev = self.last
        self.last = (seq, stamp, gray, bearings, encoder)
        self.source = "Wheels"
        if (
            not prev
            or stamp - prev[1] > 0.21
            or stamp <= prev[1]
            or seq - prev[0] > 3
            or gray is None
            or prev[2] is None
        ):
            self.window.clear()
            return self.offset
        flow = background_turn(prev[2], gray, self.focal / 2)
        common = bearings.keys() & prev[3].keys()
        marker = (
            float(np.median([bearings[i] - prev[3][i] for i in common]))
            if common
            else None
        )
        if (
            flow is None
            or abs(flow) > 6
            or (marker is not None and abs(marker - flow) > 0.85)
        ):
            self.window.clear()
            return self.offset
        visual = flow if marker is None else 0.75 * marker + 0.25 * flow
        self.window.append((prev[1], prev[4], visual, marker is not None))
        while self.window and stamp - self.window[0][0] > 0.46:
            self.window.popleft()
        if len(self.window) < 3 or stamp - self.window[0][0] < 0.26:
            return self.offset
        wheel = encoder - self.window[0][1]
        seen = sum(row[2] for row in self.window)
        if (
            seen > 1.15
            and wheel < 0.25
            and sum(row[2] > 0.10 for row in self.window) >= 3
        ):
            self.offset += seen - wheel
            self.source = (
                "Tag + camera" if any(row[3] for row in self.window) else "Camera"
            )
            self.window.clear()
        return self.offset

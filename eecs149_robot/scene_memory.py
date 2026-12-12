"""Camera-measured semantic locations in an odometry frame (not SLAM).

No renderer/world coordinates are accepted. Inputs are calibrated measurements
from pixels plus the robot's odometry. Multiple same-colored cubes are associated
by position; manipulation actions preserve their identities and provenance.
"""

from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import threading

from .grasp_alignment import CubeObservation
from .motion import wrap


@dataclass
class Landmark:
    kind: str
    key: str
    x: float
    y: float
    yaw: float
    first_seen: float
    last_seen: float
    color: str = ""
    samples: int = 1
    confirmed: bool = False
    visible: bool = True
    state: str = "observed"
    revisions: int = 0


def angle_delta(a, b, kind):
    return (
        (a - b + math.pi / 4) % (math.pi / 2) - math.pi / 4
        if kind == "cube"
        else wrap(a - b)
    )


class SceneMemory:
    """Require three consistent frames, fuse estimates, retain out-of-view items.

    Three consistent displaced observations relocate an object; a single outlier
    does not overwrite a confirmed location. Carried/placed transitions are explicit
    action estimates and never count as camera detections.
    """

    def __init__(self, frame_id="hitl-odometry", path=None):
        self.frame_id = frame_id
        self.path = Path(path) if path else None
        self.items = {}
        self.pending = {}
        self.events = []
        self.lock = threading.RLock()
        self.last_save = float("-inf")
        self.next_cube = 1

    def begin_frame(self):
        with self.lock:
            for item in self.items.values():
                item.visible = False

    def observe(self, kind, key, x, y, yaw, now, color=""):
        if kind not in ("cube", "tag") or not all(
            math.isfinite(v) for v in (x, y, yaw, now)
        ):
            return False
        if max(abs(x), abs(y)) > 1.05:
            return False
        identity = f"{kind}:{key}"
        measurement = Landmark(kind, str(key), x, y, yaw, now, now, color)
        with self.lock:
            old = self.items.get(identity)
            if old and (old.state == "carried" or now <= old.last_seen):
                return False
            if (
                old
                and math.hypot(x - old.x, y - old.y) < 0.035
                and abs(angle_delta(yaw, old.yaw, kind)) < math.radians(15)
            ):
                self.pending.pop(identity, None)
                alpha = 0.25
                old.x += alpha * (x - old.x)
                old.y += alpha * (y - old.y)
                old.yaw = wrap(old.yaw + alpha * angle_delta(yaw, old.yaw, kind))
                old.last_seen, old.visible = now, True
                old.samples += 1
                if (
                    not old.confirmed
                    and old.samples >= 3
                    and now - old.first_seen >= 0.15
                ):
                    old.confirmed = True
                    self.events.append(
                        dict(
                            event="discovered",
                            kind=kind,
                            key=str(key),
                            at=now,
                            x=old.x,
                            y=old.y,
                        )
                    )
                return old.confirmed
            if old is None:
                self.items[identity] = measurement
                return False
            candidate = self.pending.get(identity)
            if (
                candidate
                and math.hypot(x - candidate.x, y - candidate.y) < 0.025
                and abs(angle_delta(yaw, candidate.yaw, kind)) < math.radians(12)
            ):
                candidate.samples += 1
                candidate.x = (candidate.x + x) / 2
                candidate.y = (candidate.y + y) / 2
                candidate.yaw = wrap(
                    candidate.yaw + 0.5 * angle_delta(yaw, candidate.yaw, kind)
                )
                candidate.last_seen = now
                if candidate.samples >= 3 and now - candidate.first_seen >= 0.15:
                    candidate.confirmed = True
                    candidate.state = old.state
                    candidate.revisions = old.revisions + 1
                    self.items[identity] = candidate
                    self.pending.pop(identity)
                    self.events.append(
                        dict(
                            event="relocated" if old.confirmed else "discovered",
                            kind=kind,
                            key=str(key),
                            at=now,
                            x=candidate.x,
                            y=candidate.y,
                        )
                    )
                    return True
            else:
                self.pending[identity] = measurement
            return False

    def get(self, kind, key):
        with self.lock:
            item = self.items.get(f"{kind}:{key}")
            if not item or not item.confirmed:
                return None
            return Landmark(**asdict(item))

    def cube(self, key):
        item = self.get("cube", key)
        if item is None or item.state == "carried":
            raise RuntimeError(f"Cube {key} has no confirmed available camera location")
        return CubeObservation(
            item.color, item.x, item.y, item.yaw, 0.045, item.last_seen
        )

    def observe_cubes(self, observations, now):
        used = set()
        with self.lock:
            for obs in observations:
                candidates = [
                    x
                    for x in self.items.values()
                    if x.kind == "cube"
                    and x.color == obs.color
                    and x.state != "carried"
                    and x.key not in used
                    and math.hypot(x.x - obs.x, x.y - obs.y) < 0.04
                ]
                if candidates:
                    key = min(
                        candidates, key=lambda x: math.hypot(x.x - obs.x, x.y - obs.y)
                    ).key
                else:
                    key = f"{obs.color}-{self.next_cube:03d}"
                    self.next_cube += 1
                used.add(key)
                self.observe("cube", key, obs.x, obs.y, obs.yaw, now, obs.color)
            self.classify_sources()

    def classify_sources(self):
        """Learn stock clusters only after all recipient exclusion zones are known."""
        with self.lock:
            tags = [self.get("tag", str(i)) for i in range(4)]
            if any(t is None for t in tags):
                return

            def at_recipient(c):
                return any(
                    math.hypot(
                        c.x - t.x - 0.14 * math.cos(t.yaw),
                        c.y - t.y - 0.14 * math.sin(t.yaw),
                    )
                    < 0.12
                    for t in tags
                )

            cubes = [c for c in self.items.values() if c.kind == "cube" and c.confirmed]
            for c in cubes:
                if c.state in ("carried", "delivered"):
                    continue  # actions establish permanent non-stock provenance
                if at_recipient(c):
                    c.state = "recipient"
                elif c.state == "observed" and any(
                    o.key != c.key
                    and o.color == c.color
                    and o.state not in ("carried", "delivered", "recipient")
                    and not at_recipient(o)
                    and math.hypot(o.x - c.x, o.y - c.y) < 0.22
                    for o in cubes
                ):
                    c.state = "source"

    def available(self, color):
        with self.lock:
            return [
                Landmark(**asdict(c))
                for c in self.items.values()
                if c.kind == "cube"
                and c.color == color
                and c.confirmed
                and c.state == "source"
            ]

    def action_pose(self, key, x, y, yaw, state):
        with self.lock:
            item = self.items.get(f"cube:{key}")
            if not item or not item.confirmed:
                raise RuntimeError("Cannot move an undiscovered cube in memory")
            if item.state != state:
                self.events.append(dict(event=state, kind="cube", key=key, x=x, y=y))
            item.x, item.y, item.yaw, item.state = x, y, yaw, state
            item.visible = False
            self.pending.pop(f"cube:{key}", None)

    def snapshot(self):
        with self.lock:
            return dict(
                schema_version=1,
                frame_id=self.frame_id,
                source="camera pixels + calibrated geometry + odometry",
                landmarks=[asdict(x) for x in self.items.values()],
                events=list(self.events),
            )

    def save(self, now, force=False):
        if not self.path or (not force and now - self.last_save < 0.5):
            return
        with self.lock:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temp = self.path.with_suffix(".tmp")
            temp.write_text(json.dumps(self.snapshot(), indent=2) + "\n")
            temp.replace(self.path)
            self.last_save = now

    @classmethod
    def load(cls, path, frame_id):
        data = json.loads(Path(path).read_text())
        if data["frame_id"] != frame_id:
            raise ValueError("Saved map and current odometry frames do not match")
        result = cls(frame_id, path)
        for row in data["landmarks"]:
            item = Landmark(**row)
            item.visible = False
            # Saved measurements are historical; a reboot can reset the
            # monotonic clock. Require new live samples for freshness.
            item.last_seen = 0.0
            result.items[f"{item.kind}:{item.key}"] = item
        result.events = data["events"]
        result.next_cube = 1 + max(
            (
                int(x.key.rsplit("-", 1)[-1])
                for x in result.items.values()
                if x.kind == "cube"
            ),
            default=0,
        )
        return result

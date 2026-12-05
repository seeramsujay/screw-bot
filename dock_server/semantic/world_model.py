"""Floor-object world model on top of the Semantic Mapping Engine.

ToF clusters become `SemanticObject`s in a `SemanticMap` (persistent, JSON/SQLite
serialisable, queryable with the engine's own `find_within_radius` / `find_nearest`).
This module adds what a picking robot needs on top: track-and-merge, ghost
expiry, pick status, and the drum-or-arm decision.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Callable, Dict, Iterable, List, Optional, Tuple

from semantic_mapping_core import ObjectClass, Pose3D, SemanticMap, SemanticObject, Vector3D
from semantic_mapping_core.types import BoundingBox3D

from dock_server.perception.tof_scanner import ObjectCluster, size_class as _size_class

FERROUS_LABELS = {"Bolt", "Screw", "Nut", "Washer"}

PENDING = "pending"
PICKED = "picked"
FAILED = "failed"

METHOD_DRUM = "drum"
METHOD_ARM = "arm"


@dataclass(frozen=True)
class PickTarget:
    object_id: int
    x_m: float
    y_m: float
    size_class: str
    label: str
    method: str
    attempts: int
    confirmed: bool = True


class FloorSemanticMap:
    """Tracks pickable floor objects inside a SemanticMap."""

    def __init__(
        self,
        semantic_map: Optional[SemanticMap] = None,
        assoc_radius_m: float = 0.06,
        confirm_hits: int = 2,
        max_misses: int = 2,
        max_attempts: int = 3,
        drum_max_extent_m: float = 0.060,
        arm_max_extent_m: float = 0.11,
        room_id: str = "garage",
    ) -> None:
        self.map = semantic_map or SemanticMap(map_id="screw_bot_floor", name="Garage floor objects")
        self.assoc_radius_m = assoc_radius_m
        self.confirm_hits = confirm_hits
        self.max_misses = max_misses
        self.max_attempts = max_attempts
        self.drum_max_extent_m = drum_max_extent_m
        self.arm_max_extent_m = arm_max_extent_m
        self.room_id = room_id
        self._next_id = 1

    # -- ingestion ------------------------------------------------------------
    def update_from_sweep(
        self,
        clusters: Iterable[ObjectCluster],
        visible: Callable[[float, float], bool],
        now_s: Optional[float] = None,
        stationary: bool = True,
        allow_new: bool = True,
        protect: Iterable[int] = (),
    ) -> List[int]:
        """Merge one full ToF revolution.

        Ghost expiry applies only to ToF-sourced large/tall objects for which
        `visible(x, y)` is true (inside the swept sector, where they cannot be
        missed), and only for stationary sweeps. Short objects can fall between
        zone rows, so a missing return says nothing about them.
        """
        now = time.time() if now_s is None else now_s
        seen: set[int] = set()
        for c in clusters:
            oid = self._merge(c, now, "tof", allow_new)
            if oid is not None:
                seen.add(oid)
        if not stationary:
            return sorted(seen)
        protect = set(protect)
        for obj in list(self.map.objects.values()):
            if obj.id in seen or obj.id in protect or obj.attributes.get("status") != PENDING:
                continue
            if obj.attributes.get("source") != "tof" or obj.attributes.get("size_class") == "small":
                continue
            if visible(obj.pose.position.x, obj.pose.position.y):
                obj.attributes["misses"] = int(obj.attributes.get("misses", 0)) + 1
                if obj.attributes["misses"] >= self.max_misses:
                    self.map.remove_object(obj.id)
        return sorted(seen)

    def update_from_fpv(self, dets_world: Iterable[Tuple[str, float, float, float]], now_s: Optional[float] = None) -> List[int]:
        """Merge FPV fastener detections: (label, confidence, world_x, world_y)."""
        now = time.time() if now_s is None else now_s
        ids = []
        for label, conf, x, y in dets_world:
            c = ObjectCluster(x_m=x, y_m=y, height_m=0.008, extent_m=0.02, n_hits=1, t_s=now)
            oid = self._merge(c, now, "fpv")
            self.apply_fpv_label(x, y, label, conf)
            ids.append(oid)
        return ids

    def _merge(self, c: ObjectCluster, now: float, source: str = "tof", allow_new: bool = True) -> Optional[int]:
        # Gate grows with object size: a bottle seen from two sides must stay one object.
        search = self.assoc_radius_m + max(c.extent_m, 0.12) / 2.0
        near = [
            (o, d)
            for o, d in self.map.find_within_radius(Vector3D(c.x_m, c.y_m, 0.0), search)
            if o.attributes.get("kind") == "floor_object"
            and d <= self.assoc_radius_m + 0.5 * max(c.extent_m, float(o.attributes.get("extent_m", 0.0)))
        ]
        # A sighting at an object we already gave up on is that object, not a new one
        # (otherwise every frame re-creates it and the mission retries forever).
        for o, _ in near:
            if o.attributes.get("status") == FAILED:
                o.last_updated = now
                return o.id
        match = [(o, d) for o, d in near if o.attributes.get("status") == PENDING]
        if match:
            obj = match[0][0]
            n = int(obj.attributes.get("n_obs", 1))
            w = 1.0 / (n + 1)
            p = obj.pose.position
            p.x += w * (c.x_m - p.x)
            p.y += w * (c.y_m - p.y)
            obj.attributes["n_obs"] = n + 1
            obj.attributes["misses"] = 0
            # height: tallest robust estimate seen (a ToF sees more of an object from closer);
            # extent: running mean, so one noisy sweep cannot make a box "too wide"
            obj.attributes["height_m"] = max(float(obj.attributes["height_m"]), c.height_m)
            if c.extent_m > 0:
                obj.attributes["extent_m"] = float(obj.attributes["extent_m"]) + w * (c.extent_m - float(obj.attributes["extent_m"]))
            if source == "fpv":
                obj.attributes["source"] = obj.attributes.get("source") or "fpv"
            else:
                # ToF extent/height refine the vision guess; FPV alone never grows an object.
                obj.attributes["size_class"] = _size_class(obj.attributes["height_m"], obj.attributes["extent_m"])
            obj.last_updated = now
            self._sync_bbox(obj)
            return obj.id

        if not allow_new:
            return None
        oid = self._next_id
        self._next_id += 1
        size_class = c.size_class
        obj = SemanticObject(
            id=oid,
            name=f"floor_object_{oid}",
            class_id=int(ObjectClass.OBSTACLE if size_class == "tall" else ObjectClass.UNKNOWN),
            pose=Pose3D.from_xy_yaw(c.x_m, c.y_m, 0.0),
            confidence=0.5,
            room_id=self.room_id,
            is_static=False,
            last_updated=now,
            attributes={
                "kind": "floor_object",
                "source": source,
                "status": PENDING,
                "size_class": size_class,
                "height_m": c.height_m,
                "extent_m": c.extent_m,
                "label": "unknown",
                "material": "unknown",
                "n_obs": 1,
                "misses": 0,
                "attempts": 0,
            },
        )
        self._sync_bbox(obj)
        self.map.add_object(obj)
        return oid

    @staticmethod
    def _sync_bbox(obj: SemanticObject) -> None:
        e = max(0.01, float(obj.attributes["extent_m"]))
        h = max(0.01, float(obj.attributes["height_m"]))
        obj.bbox = BoundingBox3D(Vector3D(obj.pose.position.x, obj.pose.position.y, h / 2), Vector3D(e, e, h))

    def apply_fpv_label(self, x_m: float, y_m: float, label: str, confidence: float) -> Optional[int]:
        """Attach a vision class (Bolt/Screw/...) to the nearest pending object."""
        res = self.map.find_nearest(Vector3D(x_m, y_m, 0.0), max_distance=self.assoc_radius_m * 1.5)
        if not res or res[0].attributes.get("status") != PENDING:
            return None
        obj = res[0]
        obj.attributes["label"] = label
        obj.attributes["material"] = "ferrous" if label in FERROUS_LABELS else "unknown"
        obj.confidence = max(obj.confidence, confidence)
        return obj.id

    # -- picking policy --------------------------------------------------------
    def choose_method(self, obj: SemanticObject, arm_available: bool) -> Optional[str]:
        """Drum for small things a magnet can take; arm for the rest and for drum failures.

        The drum is tried first on small unlabeled objects (ToF cannot see material);
        a failed attempt escalates the same object to the arm.
        """
        a = obj.attributes
        drum_ok = (
            a["size_class"] == "small"
            and float(a["extent_m"]) <= self.drum_max_extent_m
            and a.get("material") != "non_ferrous"
            and not a.get("drum_failed")
        )
        if drum_ok:
            return METHOD_DRUM
        if a.get("unreachable"):
            return None
        if float(a["extent_m"]) > self.arm_max_extent_m:
            return None   # wider than the gripper opening: leave it, keep it as an obstacle
        return METHOD_ARM if arm_available else None

    def is_confirmed(self, obj: SemanticObject) -> bool:
        return int(obj.attributes.get("n_obs", 1)) >= self.confirm_hits

    def next_target(
        self, from_xy: Tuple[float, float], arm_available: bool, include_unconfirmed: bool = False
    ) -> Optional[PickTarget]:
        """Nearest confirmed pickable object; if none and `include_unconfirmed`, the nearest
        single-sighting object (the mission drives over to look at it again)."""
        best: Optional[Tuple[Tuple[int, float], PickTarget]] = None
        for obj in self.map.find_objects():
            a = obj.attributes
            if a.get("kind") != "floor_object" or a.get("status") != PENDING:
                continue
            if int(a.get("attempts", 0)) >= self.max_attempts:
                continue
            confirmed = self.is_confirmed(obj)
            if not confirmed and not include_unconfirmed:
                continue
            method = self.choose_method(obj, arm_available)
            if method is None:
                continue
            d = math.hypot(obj.pose.position.x - from_xy[0], obj.pose.position.y - from_xy[1])
            tgt = PickTarget(
                obj.id, obj.pose.position.x, obj.pose.position.y,
                a["size_class"], a["label"], method, int(a.get("attempts", 0)), confirmed,
            )
            key = (0 if confirmed else 1, d)
            if best is None or key < best[0]:
                best = (key, tgt)
        return best[1] if best else None

    def mark_drum_unreachable(self, object_id: int) -> None:
        """The drum cannot be brought over it (e.g. against a wall): let the arm try. Material unknown."""
        obj = self.map.get_object(object_id)
        if obj:
            obj.attributes["drum_failed"] = True
            obj.attributes["drum_unreachable"] = True

    def mark_unreachable(self, object_id: int, reason: str) -> None:
        """No collision-free pose puts the tool over it: stop trying, keep it on the map."""
        obj = self.map.get_object(object_id)
        if obj:
            obj.attributes.update(status=FAILED, unreachable=True, fail_reason=reason)

    def mark_inspect_miss(self, object_id: int) -> None:
        """A re-look found nothing: count it, and drop the sighting after two misses."""
        obj = self.map.get_object(object_id)
        if not obj:
            return
        obj.attributes["inspect_misses"] = int(obj.attributes.get("inspect_misses", 0)) + 1
        if obj.attributes["inspect_misses"] >= 2:
            self.map.remove_object(object_id)

    def obstacles(self, exclude_id: Optional[int] = None) -> List[Tuple[float, float, float]]:
        """(x, y, radius) of mapped things the base must not drive into."""
        out = []
        for o in self.map.find_objects():
            if o.id == exclude_id:
                continue
            a = o.attributes
            if a.get("kind") == "floor_object" and a.get("status") != PICKED and a.get("size_class") in ("large", "tall"):
                out.append((o.pose.position.x, o.pose.position.y, max(0.03, float(a.get("extent_m", 0.0)) / 2)))
        return out

    # -- outcomes ---------------------------------------------------------------
    def mark_picked(self, object_id: int, method: str) -> None:
        obj = self.map.get_object(object_id)
        if obj:
            obj.attributes.update(status=PICKED, picked_by=method)

    def mark_attempt_failed(self, object_id: int, method: str) -> None:
        obj = self.map.get_object(object_id)
        if not obj:
            return
        obj.attributes["attempts"] = int(obj.attributes.get("attempts", 0)) + 1
        if method == METHOD_DRUM:
            obj.attributes["drum_failed"] = True
            obj.attributes["material"] = "non_ferrous"
        if obj.attributes["attempts"] >= self.max_attempts:
            obj.attributes["status"] = FAILED

    def remaining(self) -> List[SemanticObject]:
        return [o for o in self.map.find_objects() if o.attributes.get("kind") == "floor_object"
                and o.attributes.get("status") == PENDING]

    def summary(self) -> Dict[str, int]:
        out = {PENDING: 0, PICKED: 0, FAILED: 0}
        for o in self.map.find_objects():
            if o.attributes.get("kind") == "floor_object":
                out[o.attributes.get("status", PENDING)] += 1
        return out

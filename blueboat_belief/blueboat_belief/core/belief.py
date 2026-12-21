"""The Belief facade: ingestion, event ordering, rendering, disc query (docs/MATH.md).

Inputs are plain dataclasses (``ros/adapters.py`` builds them from ROS messages, duck-typed).
Every time is an explicit float on the sonar-profile clock. No exception escapes on bad sensor
data: each rejection is counted by reason (``REASONS``).
"""

from __future__ import annotations

import bisect
import math
from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Optional, Tuple

import numpy as np

from .alignment import Aligner
from .area import FORMAT_WORLD, SurveyArea, grid_for_area
from .config import BeliefConfig, effective_ignore_classes
from .contacts import ContactTable, make_contact_table, valid_covariance
from .coverage import CoverageTimeline, RecordTimeline
from .geometry import PORT, STARBOARD, look_bearing, sector_of, sensor_xy, side_of_point
from .grid import Grid
from .pose import FrozenPoseDetector, PoseBuffer
from .turn import TurnEstimator

REASONS = (
    "nan_input", "frozen_pose", "altitude_unknown", "time_reset", "no_pose_at_stamp",
    "outside_area", "bad_covariance", "alignment_pending", "alignment_queue_overflow",
    "no_fix", "ignored_class", "unknown_class", "duplicate_detection", "stale_detection",
    "future_detection", "zero_stamp_array", "coverage_expired", "empty_ping", "bad_record",
)
STAMP_EPS_S = 1e-6               # an array and its image record carry the same stamp (ns round trip)


@dataclass(frozen=True)
class PingObs:
    t: float                     # port stamp, else starboard stamp [s]
    x: float                     # navigation pose, odom frame [m] (ProcessedSSSPing.robot_x)
    y: float
    yaw: float                   # rad ENU
    water_depth: float
    port_ping_number: int
    starboard_ping_number: int
    port_y: np.ndarray           # float32, signed ground offsets (> 0), near -> far
    port_db: np.ndarray
    starboard_y: np.ndarray      # (< 0)
    starboard_db: np.ndarray
    # the transducers' fore/aft arm from (x, y) along the heading, + forward [m]
    # (ProcessedSSSPing.transducer_x_offset); last and defaulted, so 11-field callers still work
    transducer_x_offset: float = 0.0


@dataclass(frozen=True)
class Det:
    id: str
    t_row: float
    x: float                     # odom frame [m]
    y: float
    theta: float                 # boat heading at the row (GCS compass) [rad]
    class_name: str
    score: float
    cov: np.ndarray              # (2, 2) m^2, odom frame
    size_x: float = float("nan")
    size_y: float = float("nan")


@dataclass(frozen=True)
class DetArray:
    t: float                     # image newest-row time [s]; 0 = unknown
    detections: Tuple[Det, ...] = ()


@dataclass(frozen=True)
class ImageRec:
    """What Belief reads from one Perception image record (docs/MATH.md §8.2)."""
    key: str                     # "<stream_id>/<image_id>"
    t_min: float                 # oldest row time [s], sonar-profile clock
    t_max: float                 # newest row time [s] = the stamp of the image's detection array
    searched: bool               # the detector ran on pixels (status "ran", detections not null)
    dummy: bool = False          # a dummy detector searches nothing
    calibrated: Optional[bool] = None
    detector: str = ""
    near_range_mask_m: float = 0.0


@dataclass(frozen=True)
class OdomObs:
    t: float
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class FixObs:
    t: float
    lat: float
    lon: float
    status: int


@dataclass(order=True)
class _Pending:
    t: float
    kind: int                    # 0 = ping (first on ties), 1 = detection
    seq: int
    obj: object = field(compare=False)
    stamp: float = field(compare=False, default=0.0)


class Belief:
    def __init__(self, cfg: BeliefConfig, area: SurveyArea) -> None:
        self.cfg = cfg
        self.area = area
        self.geom, self.inside = grid_for_area(area, cfg.grid.resolution_m)
        self.grid = Grid(cfg, self.geom, self.inside)
        self.contacts: ContactTable = make_contact_table(cfg)   # v1, or map v2 (MATH §9.11)
        self.ignore_classes = frozenset(effective_ignore_classes(cfg))
        self.aligner = Aligner(cfg.alignment, area.lat0, area.lon0,
                               expect_identity=(area.source_format == FORMAT_WORLD))
        tol, span = cfg.pose.stamp_tolerance_s, cfg.pose.buffer_s
        self.odom_buf = PoseBuffer(tol, span)
        self.ping_buf = PoseBuffer(tol, span)
        self.frozen_ping = FrozenPoseDetector(cfg.pose.frozen_count)
        self.frozen_odom = FrozenPoseDetector(cfg.pose.frozen_count)
        self.timeline = CoverageTimeline(cfg.coverage.max_array_gap_s)
        self.rtimeline = RecordTimeline()
        # MATH §8: "records" from the start, never ("arrays"), or from the first valid record ("auto")
        self.records_mode = cfg.coverage.source == "records"
        self._held_records: List[ImageRec] = []
        self._newest_array_t = -math.inf
        self.observed_calibrated: Optional[bool] = None      # from the newest image record
        self.observed_detector = ""
        self.observed_near_range_mask_m = 0.0
        self.turn = TurnEstimator(cfg.turn)
        # the fore/aft arm (MATH §1 item 7): the newest fed ping's (odometry fallback of a
        # detection pose), and the range of the arms of the applied pings (provenance)
        self._newest_x_offset = (cfg.ping.transducer_x_offset_m
                                 if cfg.ping.transducer_x_offset_source == "config" else 0.0)
        self._x_offset_lo = math.inf
        self._x_offset_hi = -math.inf
        self.counters: Dict[str, int] = {r: 0 for r in REASONS}
        self.stats: Dict[str, int] = {"pings": 0, "pings_covered": 0, "pings_geometry_only": 0,
                                      "arrays": 0, "detections": 0, "contacts_created": 0,
                                      "fixes": 0, "odom": 0, "backscan_pings": 0,
                                      "backscan_samples": 0, "detections_class_other": 0,
                                      "records": 0, "records_searched": 0,
                                      "records_unsearched": 0, "records_without_array": 0,
                                      "records_overlap": 0}
        self.epoch = 0
        self.newest_ping_t = -math.inf
        self.last_event_t = 0.0
        self._pending: List[_Pending] = []
        self._seq = 0
        self._queue: Deque[Tuple[str, object]] = deque()
        self._seen_det: set = set()
        self._was_valid = self.aligner.valid
        if self._was_valid:
            self.contacts.set_sigma_align(self.aligner.sigma)

    # ============================================================ ingestion (public)
    def ingest_odom(self, o: OdomObs) -> None:
        if not all(math.isfinite(v) for v in (o.t, o.x, o.y, o.yaw)):
            self._count("nan_input")
            return
        if self.frozen_odom.update(o.x, o.y):
            self._count("frozen_pose")
            return
        self.stats["odom"] += 1
        self.odom_buf.add(o.t, o.x, o.y, o.yaw)

    def ingest_fix(self, f: FixObs) -> None:
        if not math.isfinite(f.t):
            self._count("nan_input")
            return
        self.stats["fixes"] += 1
        reason = self.aligner.add_fix(f.t, f.lat, f.lon, int(f.status), self.odom_buf)
        if reason:
            self._count(reason)
        self._check_alignment()

    def ingest_ping(self, p: PingObs) -> None:
        a = self._x_offset(p)
        if not all(math.isfinite(v) for v in (p.t, p.x, p.y, p.yaw, p.water_depth, a)):
            self._count("nan_input")
            return
        if self.frozen_ping.update(p.x, p.y):       # the published pose itself (MATH §1 item 7)
            self._count("frozen_pose")
            return
        if p.t < self.newest_ping_t - self.cfg.look.time_reset_s:
            self._new_epoch()
        self.newest_ping_t = max(self.newest_ping_t, p.t)
        # detection poses are the transducers' (MATH §9 item 0): each ping moved by its own arm
        sx, sy = sensor_xy(p.x, p.y, p.yaw, a)
        self.ping_buf.add(p.t, sx, sy, p.yaw)
        self._newest_x_offset = a
        if abs(p.water_depth - self.cfg.ping.unknown_water_depth_m) <= self.cfg.ping.unknown_tol_m:
            self._count("altitude_unknown")
            return
        if p.port_ping_number == 0 and p.starboard_ping_number == 0:
            self._count("empty_ping")
            return
        if not self.aligner.valid:
            self._enqueue("ping", p)
            return
        self._accept_ping(p)

    def ingest_detections(self, a: DetArray) -> None:
        if not math.isfinite(a.t) or a.t <= 0.0:
            self._count("zero_stamp_array")
            return
        # The boat pose at each detection's row is resolved now, while the pose buffers still
        # hold it. A detection is applied later (when released, MATH §8), possibly after the
        # buffers have moved on.
        poses = tuple(self._pose_at(d.t_row) for d in a.detections)
        if not self.aligner.valid:
            self._enqueue("dets", (a, poses))
            return
        self._accept_dets(a, poses)

    def _pose_at(self, t: float) -> Optional[Tuple[float, float, float]]:
        """The transducers' pose at ``t`` (MATH §9 item 0): from the ping poses, each moved by its
        own arm, else from odometry moved by the newest ping's arm."""
        if not math.isfinite(t):
            return None
        pose = self.ping_buf.at(t)
        if pose is not None:
            return pose
        pose = self.odom_buf.at(t)
        if pose is None:
            return None
        sx, sy = sensor_xy(pose[0], pose[1], pose[2], self._newest_x_offset)
        return sx, sy, pose[2]

    def _x_offset(self, p: PingObs) -> float:
        """The fore/aft arm this ping is placed with (MATH §1 item 7): the message's, or the
        configured one (``ping.transducer_x_offset_source: config``). NaN if it is not a number."""
        c = self.cfg.ping
        if c.transducer_x_offset_source == "config":
            return float(c.transducer_x_offset_m)
        try:
            return float(p.transducer_x_offset)
        except (TypeError, ValueError):
            return math.nan

    def ingest_record(self, r: ImageRec) -> None:
        """One Perception image record (MATH §8.2). Ignored when ``coverage.source`` is
        ``arrays``; switches ``auto`` to records on the first valid one."""
        if not (math.isfinite(r.t_min) and math.isfinite(r.t_max)) or r.t_max <= 0.0 \
                or r.t_min > r.t_max:
            self._count("bad_record")
            return
        self.stats["records"] += 1
        self.observed_calibrated = r.calibrated
        self.observed_detector = r.detector
        self.observed_near_range_mask_m = float(r.near_range_mask_m)
        if self.cfg.coverage.source == "arrays" or not self.cfg.coverage.require_detector:
            return
        if not self.aligner.valid:
            self._enqueue("rec", r)
            return
        self._accept_record(r)

    def reject_record(self) -> None:
        """An image record that could not be read (malformed JSON, other schema, no time span)."""
        self._count("bad_record")

    def finish(self) -> None:
        """End of input: release everything pending (coverage judged as is), close every look."""
        self._apply_held_records(math.inf, missing=True)
        self._release(math.inf)
        self.contacts.close_all()

    # ============================================================ internals
    def _count(self, reason: str, n: int = 1) -> None:
        self.counters[reason] += n

    def _enqueue(self, kind: str, obj: object) -> None:
        self._count("alignment_pending")
        if len(self._queue) >= self.cfg.alignment.queue_max:
            self._queue.popleft()
            self._count("alignment_queue_overflow")
        self._queue.append((kind, obj))

    def _check_alignment(self) -> None:
        if self.aligner.valid and not self._was_valid:
            self._was_valid = True
            self.contacts.set_sigma_align(self.aligner.sigma)
            while self._queue:
                kind, obj = self._queue.popleft()
                if kind == "ping":
                    self._accept_ping(obj)          # type: ignore[arg-type]
                elif kind == "rec":
                    self._accept_record(obj)        # type: ignore[arg-type]
                else:
                    self._accept_dets(*obj)         # type: ignore[misc]

    def _new_epoch(self) -> None:
        self._count("time_reset")
        self._apply_held_records(math.inf, missing=True)
        self._release(math.inf)
        self.contacts.close_all()
        self.timeline.clear()
        self.rtimeline.clear()
        self._newest_array_t = -math.inf
        self.turn.clear()
        self.ping_buf.clear()
        self._seen_det.clear()
        self.epoch += 1
        self.newest_ping_t = -math.inf

    def _push(self, t: float, kind: int, obj: object, stamp: float = 0.0) -> None:
        self._seq += 1
        bisect.insort(self._pending, _Pending(t=t, kind=kind, seq=self._seq, obj=obj, stamp=stamp))

    def _accept_ping(self, p: PingObs) -> None:
        if not self.cfg.coverage.require_detector:
            self._process_ping(p, covered=True)
            return
        self._push(p.t, 0, p)
        self._expire(p.t)

    def _accept_record(self, r: ImageRec) -> None:
        """MATH §8.2: a record is applied once its own detection array has been seen."""
        self.records_mode = True                            # "auto": records from now on
        self._apply_held_records(math.inf, missing=True)    # older ones: their array never came
        if self._newest_array_t >= r.t_max - STAMP_EPS_S:
            self._apply_record(r)
        else:
            self._held_records.append(r)

    def _apply_held_records(self, array_t: float, missing: bool) -> None:
        """Apply the held records whose array stamp is ``<= array_t``, in arrival order."""
        keep: List[ImageRec] = []
        for r in self._held_records:
            if r.t_max <= array_t + STAMP_EPS_S:
                if missing:
                    self.stats["records_without_array"] += 1
                self._apply_record(r)
            else:
                keep.append(r)
        self._held_records = keep

    def _apply_record(self, r: ImageRec) -> None:
        searched = r.searched and not r.dummy
        self.stats["records_searched" if searched else "records_unsearched"] += 1
        if self.rtimeline.add(r.t_min, r.t_max, searched):
            self.stats["records_overlap"] += 1
        self._release(self.rtimeline.release_bound)
        self._expire(r.t_max)

    def _accept_dets(self, a: DetArray, poses: Tuple[Optional[Tuple[float, float, float]], ...]) -> None:
        self.stats["arrays"] += 1
        self._newest_array_t = max(self._newest_array_t, a.t)
        ignore = self.ignore_classes
        real = True
        for d in a.detections:
            if d.class_name in ignore:
                real = False
        if self.cfg.coverage.require_detector and not self.records_mode:
            self.timeline.add_array(a.t, real)
        for d, pose in sorted(zip(a.detections, poses), key=lambda dp: (dp[0].t_row, dp[0].id)):
            if d.class_name in ignore:
                self._count("ignored_class")
                continue
            if not all(math.isfinite(v) for v in (d.t_row, d.x, d.y, d.score)):
                self._count("nan_input")
                continue
            if d.t_row > a.t + 1e-6:
                self._count("future_detection")
                continue
            if d.t_row < self.newest_ping_t - (self.cfg.coverage.wait_s + self.cfg.look.timeout_s):
                self._count("stale_detection")
                continue
            key = (d.id, round(d.t_row, 6))
            if key in self._seen_det:
                self._count("duplicate_detection")
                continue
            if pose is None:
                self._count("no_pose_at_stamp")
                continue
            self._seen_det.add(key)
            self._push(d.t_row, 1, (d, pose), stamp=a.t)
        if self.cfg.coverage.require_detector:
            if self.records_mode:
                self._apply_held_records(a.t, missing=False)
            else:
                self._release(self.timeline.release_bound)
            self._expire(a.t)
        else:
            self._release(math.inf)

    def _release(self, bound: float) -> None:
        while self._pending and self._pending[0].t <= bound:
            ev = self._pending.pop(0)
            self._dispatch(ev, gated=True)

    def _expire(self, now: float) -> None:
        limit = now - self.cfg.coverage.wait_s
        while self._pending and self._pending[0].t < limit:
            ev = self._pending.pop(0)
            if ev.kind == 0:
                self._count("coverage_expired")
            self._dispatch(ev, gated=True)

    def _dispatch(self, ev: _Pending, gated: bool) -> None:
        if ev.kind == 0:
            if not gated:
                covered = True
            elif self.records_mode:
                covered = self.rtimeline.covered(ev.t)
            else:
                covered = self.timeline.covered(ev.t)
            self._process_ping(ev.obj, covered)     # type: ignore[arg-type]
        else:
            d, pose = ev.obj                        # type: ignore[misc]
            self._process_det(d, pose, ev.stamp)

    # ------------------------------------------------------------ evidence
    def _contact_cells(self) -> Dict[int, int]:
        out: Dict[int, int] = {}
        for uid in sorted(self.contacts.contacts):
            c = self.contacts.contacts[uid]
            cell = int(self.geom.cell_of(c.x, c.y))
            if cell >= 0:
                out[uid] = cell
        return out

    def _process_ping(self, p: PingObs, covered: bool) -> None:
        self.stats["pings"] += 1
        self.stats["pings_covered" if covered else "pings_geometry_only"] += 1
        a = self._x_offset(p)
        self._x_offset_lo = min(self._x_offset_lo, a)
        self._x_offset_hi = max(self._x_offset_hi, a)
        # the samples and the contact-look range start from the transducers' point (MATH §1 item 2)
        xm, ym = self.aligner.to_map(*sensor_xy(p.x, p.y, p.yaw, a))
        ccells = self._contact_cells() if self.contacts.contacts else {}
        cset = set(ccells.values())
        # the turn gate keeps the navigation pose: r* = v/|w| is the same for both (MATH §1 item 7)
        _, _, r_star, inner = self.turn.update(p.t, p.x, p.y, p.yaw)
        gate_turn = self.cfg.turn.enabled and inner != 0
        dropped_here = 0
        for side, yoff, db, present in ((PORT, p.port_y, p.port_db, p.port_ping_number != 0),
                                        (STARBOARD, p.starboard_y, p.starboard_db, p.starboard_ping_number != 0)):
            if not present:
                continue
            yoff = np.asarray(yoff, dtype=np.float64)
            db = np.asarray(db, dtype=np.float64)
            if yoff.size != db.size:
                self._count("nan_input")
                continue
            good = np.isfinite(yoff) & np.isfinite(db)
            if gate_turn and side == inner:
                back = np.abs(yoff) > r_star          # MATH §4.6: inner side beyond r* = v/|w|
                dropped_here += int(np.count_nonzero(back & good))
                good &= ~back
            if not good.all():
                yoff, db = yoff[good], db[good]
            res = self.grid.side_cells(xm, ym, p.yaw, yoff, db)
            if res is None:
                continue
            cells, pd_c, db_c = res
            k = self.grid.observe_side(p.t, self.epoch, p.yaw, side, cells, pd_c, db_c,
                                       p.water_depth, covered)
            if ccells:
                hit = {int(c): float(v) for c, v in zip(cells, pd_c) if int(c) in cset}
                if hit:
                    b = look_bearing(p.yaw, side)
                    self.contacts.observe(p.t, self.epoch, k, hit, ccells, covered, (xm, ym),
                                          math.degrees(b) % 360.0)
        if dropped_here:
            self.stats["backscan_pings"] += 1
            self.stats["backscan_samples"] += dropped_here
        self.contacts.close_due(p.t, self.epoch)
        self.last_event_t = max(self.last_event_t, p.t)

    def _fallback_cov(self, yaw: float, bearing: float, rng: float) -> np.ndarray:
        u = self.cfg.uncertainty
        Jb = rng * np.array([-math.sin(bearing), math.cos(bearing)])
        along = np.array([math.cos(yaw), math.sin(yaw)])
        across = np.array([math.cos(bearing), math.sin(bearing)])
        Rot = np.column_stack([along, across])
        D = np.diag([u.sigma_along_m ** 2, (u.sigma_across_m + u.across_per_range * rng) ** 2])
        return (u.sigma_pose_m ** 2) * np.eye(2) + np.outer(Jb, Jb) * math.radians(u.sigma_yaw_deg) ** 2 \
            + Rot @ D @ Rot.T

    def _process_det(self, d: Det, pose: Tuple[float, float, float], stamp: float) -> None:
        bx, by, yaw = pose                           # resolved at arrival (ingest_detections)
        zx, zy = self.aligner.to_map(d.x, d.y)
        cell = int(self.geom.cell_of(zx, zy))
        if cell < 0 or not self.inside[cell]:
            self._count("outside_area")
            return
        side = side_of_point(bx, by, yaw, d.x, d.y)
        b = look_bearing(yaw, side)
        k = sector_of(b, self.grid.S, self.cfg.aspect.origin_deg)
        rng = math.hypot(d.x - bx, d.y - by)
        R = np.asarray(d.cov, dtype=np.float64)
        if not valid_covariance(R):
            self._count("bad_covariance")
            R = self._fallback_cov(yaw, b, rng)
        if d.class_name not in self.contacts.class_index:
            if self.contacts.other_idx < 0:
                self._count("unknown_class")
            else:
                # not a rejection: the detection is kept under "other". Counted, because a
                # consumer that keys its model on the class then sees none of the real classes.
                self.stats["detections_class_other"] += 1
        det_id = f"{int(round(stamp * 1e9))}:{d.id}"
        c, created = self.contacts.add_detection(d.t_row, self.epoch, k, d.score,
                                                 np.array([zx, zy]), R, det_id, d.class_name,
                                                 math.degrees(b) % 360.0, rng)
        self.stats["detections"] += 1
        if created:
            self.stats["contacts_created"] += 1
        self.grid.max_conf[cell] = max(float(self.grid.max_conf[cell]), float(d.score))
        self.last_event_t = max(self.last_event_t, d.t_row)

    # ============================================================ read-outs
    def contact_mass_cells(self, c, cells_x: np.ndarray, cells_y: np.ndarray) -> np.ndarray:
        P = c.P
        inv = np.linalg.inv(P)
        dx, dy = cells_x - c.x, cells_y - c.y
        q = inv[0, 0] * dx * dx + 2 * inv[0, 1] * dx * dy + inv[1, 1] * dy * dy
        return np.exp(-0.5 * q) / (2.0 * math.pi * math.sqrt(np.linalg.det(P)))

    def render_p_target(self) -> np.ndarray:
        """MATH §11."""
        pbg = self.grid.p_background().astype(np.float64)
        keep = 1.0 - pbg
        g = self.geom
        for uid in sorted(self.contacts.contacts):
            c = self.contacts.contacts[uid]
            s = 4.0 * math.sqrt(max(np.linalg.eigvalsh(c.P)))
            c0 = max(0, int(math.floor((c.x - s - g.origin_x) / g.resolution)))
            c1 = min(g.width - 1, int(math.floor((c.x + s - g.origin_x) / g.resolution)))
            r0 = max(0, int(math.floor((c.y - s - g.origin_y) / g.resolution)))
            r1 = min(g.height - 1, int(math.floor((c.y + s - g.origin_y) / g.resolution)))
            if c0 > c1 or r0 > r1:
                continue
            cols = np.arange(c0, c1 + 1)
            rows = np.arange(r0, r1 + 1)
            cc, rr = np.meshgrid(cols, rows)
            idx = (rr * g.width + cc).ravel()
            cx = g.origin_x + (cc.ravel() + 0.5) * g.resolution
            cy = g.origin_y + (rr.ravel() + 0.5) * g.resolution
            w = self.contact_mass_cells(c, cx, cy) * g.resolution ** 2
            keep[idx] *= 1.0 - c.p_exists * np.minimum(w, 1.0)
        out = (1.0 - keep).astype(np.float32)
        out[~self.inside] = np.nan
        return out

    def contact_disc_mass(self, c, x0: float, y0: float, radius: float, step: float = 0.05) -> float:
        """MATH §12: midpoint quadrature of the contact Gaussian over the disc."""
        s = 5.0 * math.sqrt(max(np.linalg.eigvalsh(c.P)))
        xa, xb = max(x0 - radius, c.x - s), min(x0 + radius, c.x + s)
        ya, yb = max(y0 - radius, c.y - s), min(y0 + radius, c.y + s)
        if xa >= xb or ya >= yb:
            return 0.0
        nx = max(1, int(math.ceil((xb - xa) / step)))
        ny = max(1, int(math.ceil((yb - ya) / step)))
        hx, hy = (xb - xa) / nx, (yb - ya) / ny
        gx = xa + (np.arange(nx) + 0.5) * hx
        gy = ya + (np.arange(ny) + 0.5) * hy
        X, Y = np.meshgrid(gx, gy)
        X, Y = X.ravel(), Y.ravel()
        m = (X - x0) ** 2 + (Y - y0) ** 2 <= radius * radius
        if not m.any():
            return 0.0
        return float(min(1.0, self.contact_mass_cells(c, X[m], Y[m]).sum() * hx * hy))

    def query_disc(self, x0: float, y0: float, radius: float) -> dict:
        """MATH §12; backs ``QueryBelief``."""
        names = list(self.cfg.detector.class_names)
        if not (math.isfinite(x0) and math.isfinite(y0) and math.isfinite(radius)) or radius <= 0:
            return {"ok": False, "error": "x, y and radius_m must be finite, radius_m > 0"}
        cx, cy = self.geom.centres()
        sel = ((cx - x0) ** 2 + (cy - y0) ** 2 <= radius * radius) & self.inside
        pbg = self.grid.p_background().astype(np.float64)[sel]
        cov = self.grid.coverage().astype(np.float64)[sel]
        nasp = self.grid.n_aspects()[sel]
        nlk = self.grid.n_looks[sel]
        log_keep = float(np.log1p(-pbg).sum())
        expected = float(pbg.sum())
        cls = np.zeros(len(names))
        uids = []
        for uid in sorted(self.contacts.contacts):
            c = self.contacts.contacts[uid]
            m = self.contact_disc_mass(c, x0, y0, radius)
            if m <= 0.0:
                continue
            pm = c.p_exists * m
            log_keep += math.log1p(-min(pm, 1.0 - 1e-15))
            expected += pm
            cls += pm * (c.alpha / c.alpha.sum())
            if (c.x - x0) ** 2 + (c.y - y0) ** 2 <= radius * radius:
                uids.append(uid)
        tot = cls.sum()
        return {
            "ok": True, "error": "",
            "p_any": float(-math.expm1(log_keep)),
            "expected_count": expected,
            "coverage_mean": float(cov.mean()) if cov.size else float("nan"),
            "coverage_min": float(cov.min()) if cov.size else float("nan"),
            "observed_cells": int((nlk > 0).sum()),
            "total_cells": int(sel.sum()),
            "min_aspects": int(nasp.min()) if nasp.size else 0,
            "max_aspects": int(nasp.max()) if nasp.size else 0,
            "class_names": names,
            "class_distribution": (cls / tot if tot > 0 else cls).tolist(),
            "contact_uids": uids,
        }

    def area_cumulative_pd(self) -> float:
        """Bourgault 2006 Eq. 7 for one target placed uniformly in the survey area:
        P = 1 - sum_i pi_i Q_i with pi uniform over in-area cells = mean in-area coverage."""
        cov = self.grid.coverage()[self.inside]
        return float(cov.astype(np.float64).mean()) if cov.size else float("nan")

    def x_offset_range(self) -> Tuple[float, float]:
        """(min, max) of the fore/aft arms of the pings applied so far; NaN before any."""
        if self._x_offset_lo > self._x_offset_hi:
            return math.nan, math.nan
        return self._x_offset_lo, self._x_offset_hi

    def summary(self) -> Dict[str, float]:
        """Run-level numbers for /diagnostics and the snapshot manifest (not contract fields)."""
        cs = self.contacts.contacts.values()
        lo, hi = self.x_offset_range()
        return {"area_cumulative_pd": self.area_cumulative_pd(),
                "contacts": len(self.contacts.contacts),
                "contacts_confirmed": sum(1 for c in cs if c.state == 1),
                "contacts_retired": self.contacts.retired,
                "alignment_valid": bool(self.aligner.valid),
                "transducer_x_offset_min_m": lo,
                "transducer_x_offset_max_m": hi}

    def health(self) -> Tuple[str, str]:
        """(level, message) for /diagnostics: ERROR frozen pose; WARN alignment / sim check."""
        if self.frozen_ping.active or self.frozen_odom.active:
            return "ERROR", "pose frozen at (0, 0): /blueboat/odom reads zero"
        if not self.aligner.valid:
            return "WARN", f"odom->map not aligned yet ({self.aligner.n_pairs} fix pairs)"
        if self.aligner.sim_check_failed:
            return "WARN", "odom (0,0) is not the world anchor (sim cross-check)"
        if self.counters["alignment_queue_overflow"]:
            return "WARN", "observations dropped before alignment (queue overflow)"
        return "OK", "running"

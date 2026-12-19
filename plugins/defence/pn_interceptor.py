"""3D True Proportional Navigation (PN) Guidance & Rendezvous Telemetry.

Implements:
    a_cmd = N * V_c * (Omega_LOS x u_LOS)

with default navigation constant N = 4.0 and hardware G-limit clamping.
Triggers mid-air trajectory rendezvous completion when closing distance < 1.5 m,
records a tamper-evident SHA-256 hash-chained telemetry event, and enqueues the
assigned drone for return-to-base via ops.landing_queue.LandingQueue.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import hashlib
import json
import math
import time
from typing import Dict, List, Optional, Tuple

from ops.landing_queue import LandingQueue
from .cuas_iff import ClassifiedTrack, MultiLayerIFFClassifier


G0 = 9.80665
DEFAULT_PN_GAIN = 4.0
DEFAULT_RENDEZVOUS_M = 1.5
DEFAULT_MAX_G = 6.0


Vec3T = Tuple[float, float, float]


def _sub(a: Vec3T, b: Vec3T) -> Vec3T:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _add(a: Vec3T, b: Vec3T) -> Vec3T:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _scale(a: Vec3T, s: float) -> Vec3T:
    return (a[0] * s, a[1] * s, a[2] * s)


def _dot(a: Vec3T, b: Vec3T) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: Vec3T, b: Vec3T) -> Vec3T:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _norm(a: Vec3T) -> float:
    return math.sqrt(_dot(a, a))


@dataclass(frozen=True)
class PNCommand:
    accel_cmd: Vec3T
    closing_velocity_mps: float
    range_m: float
    omega_los: Vec3T
    u_los: Vec3T
    g_load: float
    clamped: bool
    rendezvous_complete: bool


@dataclass(frozen=True)
class TelemetryEvent:
    index: int
    event_type: str
    drone_id: str
    track_id: str
    range_m: float
    timestamp: float
    payload: Dict[str, object]
    prev_hash: str
    event_hash: str


class TelemetryChainLogger:
    """Append-only, tamper-evident SHA-256 hash-chained telemetry log."""

    GENESIS_HASH = '0' * 64

    def __init__(self) -> None:
        self._events: List[TelemetryEvent] = []

    @property
    def events(self) -> Tuple[TelemetryEvent, ...]:
        return tuple(self._events)

    def log(
        self,
        event_type: str,
        drone_id: str,
        track_id: str,
        range_m: float,
        payload: Optional[Dict[str, object]] = None,
        timestamp: Optional[float] = None,
    ) -> TelemetryEvent:
        ts = time.time() if timestamp is None else float(timestamp)
        prev_hash = self._events[-1].event_hash if self._events else self.GENESIS_HASH
        idx = len(self._events)
        body = {
            'index': idx,
            'event_type': str(event_type),
            'drone_id': str(drone_id),
            'track_id': str(track_id),
            'range_m': round(float(range_m), 6),
            'timestamp': round(ts, 6),
            'payload': payload or {},
            'prev_hash': prev_hash,
        }
        canonical = json.dumps(body, sort_keys=True, separators=(',', ':')).encode('utf-8')
        digest = hashlib.sha256(canonical).hexdigest()
        event = TelemetryEvent(
            index=idx,
            event_type=body['event_type'],
            drone_id=body['drone_id'],
            track_id=body['track_id'],
            range_m=float(range_m),
            timestamp=ts,
            payload=dict(body['payload']),
            prev_hash=prev_hash,
            event_hash=digest,
        )
        self._events.append(event)
        return event

    def verify_integrity(self) -> bool:
        """Recompute every SHA-256 digest and confirm chain linkage."""
        prev = self.GENESIS_HASH
        for idx, ev in enumerate(self._events):
            if ev.index != idx or ev.prev_hash != prev:
                return False
            body = {
                'index': ev.index,
                'event_type': ev.event_type,
                'drone_id': ev.drone_id,
                'track_id': ev.track_id,
                'range_m': round(float(ev.range_m), 6),
                'timestamp': round(float(ev.timestamp), 6),
                'payload': ev.payload,
                'prev_hash': ev.prev_hash,
            }
            canonical = json.dumps(body, sort_keys=True, separators=(',', ':')).encode('utf-8')
            if hashlib.sha256(canonical).hexdigest() != ev.event_hash:
                return False
            prev = ev.event_hash
        return True


class TruePNGuidance:
    """3D True Proportional Navigation: a_cmd = N * V_c * (Omega_LOS x u_LOS)."""

    def __init__(
        self,
        gain_n: float = DEFAULT_PN_GAIN,
        max_g: float = DEFAULT_MAX_G,
        rendezvous_radius_m: float = DEFAULT_RENDEZVOUS_M,
    ) -> None:
        if gain_n <= 0:
            raise ValueError('gain_n must be positive')
        if max_g <= 0:
            raise ValueError('max_g must be positive')
        if rendezvous_radius_m <= 0:
            raise ValueError('rendezvous_radius_m must be positive')
        self.gain_n = float(gain_n)
        self.max_g = float(max_g)
        self.max_accel_mps2 = self.max_g * G0
        self.rendezvous_radius_m = float(rendezvous_radius_m)

    def compute(
        self,
        interceptor_pos: Vec3T,
        interceptor_vel: Vec3T,
        target_pos: Vec3T,
        target_vel: Vec3T = (0.0, 0.0, 0.0),
    ) -> PNCommand:
        r_vec = _sub(target_pos, interceptor_pos)
        r_mag = _norm(r_vec)
        if r_mag < self.rendezvous_radius_m:
            return PNCommand(
                accel_cmd=(0.0, 0.0, 0.0),
                closing_velocity_mps=0.0,
                range_m=r_mag,
                omega_los=(0.0, 0.0, 0.0),
                u_los=(0.0, 0.0, 0.0) if r_mag <= 1e-9 else _scale(r_vec, 1.0 / r_mag),
                g_load=0.0,
                clamped=False,
                rendezvous_complete=True,
            )

        u_los = _scale(r_vec, 1.0 / r_mag)
        v_rel = _sub(target_vel, interceptor_vel)
        # Positive closing velocity when range is decreasing
        v_c = -_dot(v_rel, u_los)
        # LOS rotation rate vector: Omega_LOS = (r x v_rel) / |r|^2
        omega_los = _scale(_cross(r_vec, v_rel), 1.0 / (r_mag * r_mag))

        # True 3D PN law: a_cmd = N * V_c * (Omega_LOS x u_LOS)
        raw_accel = _scale(_cross(omega_los, u_los), self.gain_n * v_c)

        # If target is initially moving away or stationary with near-zero closing speed,
        # add a gentle pursuit acceleration along u_los within the same G budget so the
        # drone actually closes range in simulation.
        a_mag = _norm(raw_accel)
        if v_c < 0.5 and a_mag < 1e-3:
            raw_accel = _scale(u_los, min(self.max_accel_mps2 * 0.5, 4.0))
            a_mag = _norm(raw_accel)

        clamped = False
        if a_mag > self.max_accel_mps2:
            raw_accel = _scale(raw_accel, self.max_accel_mps2 / a_mag)
            a_mag = self.max_accel_mps2
            clamped = True

        return PNCommand(
            accel_cmd=raw_accel,
            closing_velocity_mps=v_c,
            range_m=r_mag,
            omega_los=omega_los,
            u_los=u_los,
            g_load=a_mag / G0,
            clamped=clamped,
            rendezvous_complete=False,
        )


class PNRendezvousController:
    """Executes PN guidance for authorized tracks, logs SHA-256 events, and queues RTH."""

    def __init__(
        self,
        guidance: Optional[TruePNGuidance] = None,
        landing_queue: Optional[LandingQueue] = None,
        telemetry_log: Optional[TelemetryChainLogger] = None,
    ) -> None:
        self.guidance = guidance or TruePNGuidance()
        self.landing_queue = landing_queue if landing_queue is not None else LandingQueue(spacing_s=0.75)
        self.telemetry_log = telemetry_log or TelemetryChainLogger()
        self.completed_tracks: Dict[str, TelemetryEvent] = {}

    def step(
        self,
        drone_id: str,
        interceptor_pos: Vec3T,
        interceptor_vel: Vec3T,
        classified_track: ClassifiedTrack,
        dt: float = 0.05,
        max_speed_mps: float = 25.0,
    ) -> Tuple[PNCommand, Vec3T, Vec3T]:
        """Compute one PN guidance step and return (command, next_pos, next_vel)."""
        if not MultiLayerIFFClassifier.authorize_rendezvous(classified_track):
            raise PermissionError(
                f"Rendezvous locked out for track {classified_track.observation.track_id} "
                f"({classified_track.classification.value})"
            )
        track = classified_track.observation
        cmd = self.guidance.compute(
            interceptor_pos, interceptor_vel, track.position, track.velocity
        )
        if cmd.rendezvous_complete:
            if track.track_id not in self.completed_tracks:
                event = self.telemetry_log.log(
                    event_type='RENDEZVOUS_COMPLETE',
                    drone_id=str(drone_id),
                    track_id=track.track_id,
                    range_m=cmd.range_m,
                    payload={
                        'classification': classified_track.classification.value,
                        'pn_gain_n': self.guidance.gain_n,
                        'rth_queued': True,
                    },
                )
                self.completed_tracks[track.track_id] = event
                self.landing_queue.enqueue(str(drone_id), operation='landing')
            return cmd, interceptor_pos, (0.0, 0.0, 0.0)

        next_vel = _add(interceptor_vel, _scale(cmd.accel_cmd, dt))
        speed = _norm(next_vel)
        if speed > max_speed_mps:
            next_vel = _scale(next_vel, max_speed_mps / speed)
        next_pos = _add(interceptor_pos, _scale(next_vel, dt))
        return cmd, next_pos, next_vel

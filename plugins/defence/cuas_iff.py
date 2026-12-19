"""Multi-Layer IFF / Track Classifier for Sub-Mode A1 (Perimeter Monitor).

Classifies detected aerial tracks into:
  - FRIENDLY: verified via cryptographic HMAC-SHA256 mesh handshake token.
  - NEUTRAL_CIVILIAN: valid broadcast Remote-ID / NPNT beacon on normal transit corridors.
  - UNVERIFIED_TRACK: unverified RF signature, missing Remote-ID, or perimeter boundary crossing.

Strict lockout policy: active tracking and rendezvous authorization is granted
ONLY for UNVERIFIED_TRACK objects. FRIENDLY and NEUTRAL_CIVILIAN tracks are
strictly locked out.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import hashlib
import hmac
import math
import time
from typing import Iterable, Optional, Tuple

from config import HOP_KEY


class TrackClass(str, Enum):
    FRIENDLY = 'FRIENDLY'
    NEUTRAL_CIVILIAN = 'NEUTRAL_CIVILIAN'
    UNVERIFIED_TRACK = 'UNVERIFIED_TRACK'


def make_mesh_token(track_id: str, timestamp: float, group_key: bytes = HOP_KEY) -> str:
    """Create a deterministic HMAC-SHA256 handshake token for friendly mesh nodes."""
    bucket = int(timestamp)
    payload = f'{track_id}:{bucket}'.encode('utf-8')
    return hmac.new(bytes(group_key), payload, hashlib.sha256).hexdigest()


@dataclass(frozen=True)
class TrackObservation:
    track_id: str
    position: Tuple[float, float, float]
    velocity: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    rf_signature_verified: bool = False
    mesh_token: Optional[str] = None
    mesh_token_timestamp: Optional[float] = None
    remote_id_valid: bool = False
    npnt_valid: bool = False
    on_transit_corridor: bool = False
    perimeter_crossed: bool = False
    timestamp: float = field(default_factory=time.time)


@dataclass(frozen=True)
class ClassifiedTrack:
    observation: TrackObservation
    classification: TrackClass
    reason: str
    tracking_authorized: bool
    rendezvous_authorized: bool
    confidence: float


class MultiLayerIFFClassifier:
    """Three-layer aerial track classifier with strict friendly/neutral lockout."""

    def __init__(
        self,
        group_key: bytes = HOP_KEY,
        perimeter_center: Tuple[float, float] = (0.0, 0.0),
        perimeter_radius_m: float = 200.0,
        token_max_age_s: float = 5.0,
    ) -> None:
        self.group_key = bytes(group_key)
        if not self.group_key:
            raise ValueError('group_key must not be empty')
        self.perimeter_center = (float(perimeter_center[0]), float(perimeter_center[1]))
        self.perimeter_radius_m = float(perimeter_radius_m)
        self.token_max_age_s = float(token_max_age_s)

    def verify_mesh_token(self, obs: TrackObservation) -> bool:
        """Verify cryptographic HMAC-SHA256 handshake token."""
        if not obs.mesh_token:
            return False
        ref_ts = obs.timestamp if obs.mesh_token_timestamp is None else obs.mesh_token_timestamp
        if abs(obs.timestamp - ref_ts) > self.token_max_age_s:
            return False
        base_bucket = int(ref_ts)
        for delta in (0, -1, 1):
            expected = make_mesh_token(obs.track_id, base_bucket + delta, self.group_key)
            if hmac.compare_digest(obs.mesh_token, expected):
                return True
        return False

    def is_inside_perimeter(self, position: Tuple[float, float, float]) -> bool:
        dx = float(position[0]) - self.perimeter_center[0]
        dz = float(position[2]) - self.perimeter_center[1]
        return math.hypot(dx, dz) <= self.perimeter_radius_m

    def classify(self, obs: TrackObservation) -> ClassifiedTrack:
        """Classify a single track observation through the multi-layer IFF stack."""
        # Layer 1: Cryptographic mesh handshake -> FRIENDLY (strict lockout)
        if self.verify_mesh_token(obs):
            return ClassifiedTrack(
                observation=obs,
                classification=TrackClass.FRIENDLY,
                reason='verified_cryptographic_mesh_token',
                tracking_authorized=False,
                rendezvous_authorized=False,
                confidence=0.99,
            )

        # Layer 2: Valid Remote-ID / NPNT beacon on normal transit corridor
        # (only if it has not crossed into a restricted perimeter boundary)
        beacon_ok = bool(obs.remote_id_valid or obs.npnt_valid)
        crossed = bool(obs.perimeter_crossed) or self.is_inside_perimeter(obs.position)
        if beacon_ok and obs.on_transit_corridor and not obs.perimeter_crossed:
            return ClassifiedTrack(
                observation=obs,
                classification=TrackClass.NEUTRAL_CIVILIAN,
                reason='valid_remote_id_npnt_transit_corridor',
                tracking_authorized=False,
                rendezvous_authorized=False,
                confidence=0.95,
            )

        # Layer 3: Unverified RF signature, missing Remote-ID, or perimeter crossing
        reasons = []
        if not obs.rf_signature_verified:
            reasons.append('unverified_rf_signature')
        if not beacon_ok:
            reasons.append('missing_remote_id_npnt')
        if crossed:
            reasons.append('perimeter_boundary_crossing')
        if not reasons:
            reasons.append('unclassified_non_corridor_track')

        return ClassifiedTrack(
            observation=obs,
            classification=TrackClass.UNVERIFIED_TRACK,
            reason=','.join(reasons),
            tracking_authorized=True,
            rendezvous_authorized=True,
            confidence=0.90 if len(reasons) >= 2 else 0.78,
        )

    def classify_batch(self, observations: Iterable[TrackObservation]) -> Tuple[ClassifiedTrack, ...]:
        return tuple(self.classify(obs) for obs in observations)

    @staticmethod
    def authorize_rendezvous(classified: ClassifiedTrack) -> bool:
        """Strictly authorize active tracking/rendezvous ONLY on UNVERIFIED_TRACK."""
        return (
            classified.classification == TrackClass.UNVERIFIED_TRACK
            and classified.tracking_authorized
            and classified.rendezvous_authorized
        )

    def filter_actionable(self, classified_tracks: Iterable[ClassifiedTrack]) -> Tuple[ClassifiedTrack, ...]:
        """Return only UNVERIFIED_TRACK objects authorized for tracking/rendezvous."""
        return tuple(c for c in classified_tracks if self.authorize_rendezvous(c))

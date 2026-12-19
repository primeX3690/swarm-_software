"""Sub-Mode A1: SUBMODE_A1_PERIMETER_MONITOR (Perimeter Track Hunter).

Trigger: GCS_COMMAND_LAUNCH (RTH and ops/landing_queue.py active).
Pipeline: SCANNING -> ID_LOCK -> AUCTION_ASSIGNED -> RENDEZVOUS -> RTH_QUEUED
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from ops.landing_queue import LandingQueue
from .cuas_iff import ClassifiedTrack, MultiLayerIFFClassifier, TrackObservation
from .intercept_auction import (
    AuctionAssignment,
    AuctionCandidate,
    AuctionResult,
    MeshInterceptAuction,
    candidate_from_drone,
)
from .pn_interceptor import (
    PNCommand,
    PNRendezvousController,
    TelemetryChainLogger,
    TruePNGuidance,
)


SUBMODE_A1_PERIMETER_MONITOR = 'SUBMODE_A1_PERIMETER_MONITOR'
GCS_COMMAND_LAUNCH = 'GCS_COMMAND_LAUNCH'

PHASE_SCANNING = 'SCANNING'
PHASE_ID_LOCK = 'ID_LOCK'
PHASE_AUCTION_ASSIGNED = 'AUCTION_ASSIGNED'
PHASE_RENDEZVOUS = 'RENDEZVOUS'
PHASE_RTH_QUEUED = 'RTH_QUEUED'


@dataclass
class PerimeterMonitorSnapshot:
    submode: str
    trigger: str
    phase: str
    rth_enabled: bool
    landing_queue_active: bool
    classified_tracks: Tuple[ClassifiedTrack, ...]
    assignments: Dict[str, AuctionAssignment]
    heal_time_s: float
    rendezvous_completed: Tuple[str, ...]
    rth_queue_length: int
    telemetry_chain_valid: bool


class PerimeterMonitorSubMode:
    """Orchestrates Sub-Mode A1 with IFF lockout, mesh auction, PN guidance, and RTH."""

    def __init__(
        self,
        classifier: Optional[MultiLayerIFFClassifier] = None,
        auction: Optional[MeshInterceptAuction] = None,
        landing_queue: Optional[LandingQueue] = None,
        guidance: Optional[TruePNGuidance] = None,
    ) -> None:
        self.submode_id = SUBMODE_A1_PERIMETER_MONITOR
        self.trigger = GCS_COMMAND_LAUNCH
        self.rth_enabled = True
        self.landing_queue = landing_queue if landing_queue is not None else LandingQueue(spacing_s=0.75)
        self.classifier = classifier or MultiLayerIFFClassifier()
        self.auction = auction or MeshInterceptAuction()
        self.telemetry_log = TelemetryChainLogger()
        self.controller = PNRendezvousController(
            guidance=guidance or TruePNGuidance(gain_n=4.0),
            landing_queue=self.landing_queue,
            telemetry_log=self.telemetry_log,
        )
        self.active = False
        self.phase = PHASE_SCANNING
        self.last_classified: Tuple[ClassifiedTrack, ...] = ()
        self.last_auction: Optional[AuctionResult] = None
        self._active_tracks: Dict[str, ClassifiedTrack] = {}
        self.trajectories: Dict[str, List[Tuple[float, float, float]]] = {}

    def launch(self, trigger: str = GCS_COMMAND_LAUNCH) -> bool:
        """Activate Sub-Mode A1 via GCS_COMMAND_LAUNCH."""
        if trigger != GCS_COMMAND_LAUNCH:
            raise ValueError(f'Sub-Mode A1 requires trigger {GCS_COMMAND_LAUNCH!r}, got {trigger!r}')
        self.active = True
        self.phase = PHASE_SCANNING
        self.telemetry_log.log(
            event_type='SUBMODE_A1_LAUNCH',
            drone_id='GCS',
            track_id='ALL',
            range_m=0.0,
            payload={'submode': self.submode_id, 'trigger': trigger, 'rth_enabled': True},
        )
        return True

    def process_tracks(
        self,
        observations: Iterable[TrackObservation],
        drones_or_candidates: Sequence,
    ) -> AuctionResult:
        """Run multi-layer IFF classification and decentralized 1-to-1 mesh auction."""
        if not self.active:
            raise RuntimeError('Sub-Mode A1 must be launched via GCS_COMMAND_LAUNCH first')

        classified = self.classifier.classify_batch(observations)
        self.last_classified = classified
        actionable = self.classifier.filter_actionable(classified)
        self._active_tracks = {c.observation.track_id: c for c in actionable}

        if actionable:
            self.phase = PHASE_ID_LOCK
        else:
            self.phase = PHASE_SCANNING

        candidates = [
            c if isinstance(c, AuctionCandidate) else candidate_from_drone(c)
            for c in drones_or_candidates
        ]
        result = self.auction.run(candidates, classified)
        self.last_auction = result
        if result.assignments:
            self.phase = PHASE_AUCTION_ASSIGNED
            for track_id, assignment in result.assignments.items():
                self.telemetry_log.log(
                    event_type='AUCTION_ASSIGNED',
                    drone_id=assignment.drone_id,
                    track_id=track_id,
                    range_m=assignment.distance_m,
                    payload={'cost': round(assignment.cost, 4), 'heal_s': result.formation_heal.estimated_heal_time_s},
                )
        return result

    def step_guidance(
        self,
        drone_states: Dict[str, Tuple[Tuple[float, float, float], Tuple[float, float, float]]],
        dt: float = 0.05,
        max_speed_mps: float = 25.0,
    ) -> Dict[str, PNCommand]:
        """Advance 3D True PN guidance for all currently assigned UNVERIFIED_TRACKs."""
        if not self.active or self.last_auction is None:
            return {}
        commands: Dict[str, PNCommand] = {}
        any_completed = False
        for track_id, assignment in self.last_auction.assignments.items():
            track = self._active_tracks.get(track_id)
            if track is None or assignment.drone_id not in drone_states:
                continue
            pos, vel = drone_states[assignment.drone_id]
            cmd, next_pos, next_vel = self.controller.step(
                assignment.drone_id, pos, vel, track, dt=dt, max_speed_mps=max_speed_mps
            )
            drone_states[assignment.drone_id] = (next_pos, next_vel)
            self.trajectories.setdefault(assignment.drone_id, []).append(next_pos)
            commands[assignment.drone_id] = cmd
            if cmd.rendezvous_complete:
                any_completed = True
        if any_completed:
            self.phase = PHASE_RTH_QUEUED if len(self.landing_queue) > 0 else PHASE_RENDEZVOUS
        elif commands:
            self.phase = PHASE_RENDEZVOUS
        return commands

    def snapshot(self) -> PerimeterMonitorSnapshot:
        return PerimeterMonitorSnapshot(
            submode=self.submode_id,
            trigger=self.trigger,
            phase=self.phase,
            rth_enabled=self.rth_enabled,
            landing_queue_active=True,
            classified_tracks=self.last_classified,
            assignments=dict(self.last_auction.assignments) if self.last_auction else {},
            heal_time_s=self.last_auction.formation_heal.estimated_heal_time_s if self.last_auction else 0.0,
            rendezvous_completed=tuple(sorted(self.controller.completed_tracks)),
            rth_queue_length=len(self.landing_queue),
            telemetry_chain_valid=self.telemetry_log.verify_integrity(),
        )

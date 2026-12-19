"""Sub-Mode A2: SUBMODE_A2_ONEWAY_MISSION (Rail-Launched Wide-Area Autonomous Swarm).

Trigger: AUTONOMOUS_AIR_LAUNCH (> 2.5g rail launch acceleration detection).
RTH and Landing are STRICTLY DISABLED in this sub-mode.

Key capabilities:
  - Wide-area 3D dispersion (500 m - 1000 m spacing + altitude staggering)
  - Attrition resilience (references reports/attrition_20_kill6.json; dynamic
    leader re-election compatible with dag_consensus.py when 5-6 drones drop)
  - RF-Silent / optical & dead-reckoning autonomy (auto-engages EKF + optical
    flow + terrain navigation, paired with ops/gps_dropout.py when RF/GNSS lost)
  - 360-degree synchronized multi-axis convergence with time-on-target descent
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from core.ekf_fusion import EKF3


SUBMODE_A2_ONEWAY_MISSION = 'SUBMODE_A2_ONEWAY_MISSION'
AUTONOMOUS_AIR_LAUNCH = 'AUTONOMOUS_AIR_LAUNCH'
G0 = 9.80665
RAIL_LAUNCH_THRESHOLD_G = 2.5

MIN_DISPERSION_SPACING_M = 500.0
MAX_DISPERSION_SPACING_M = 1000.0

PHASE_STANDBY = 'STANDBY'
PHASE_RAIL_LAUNCH = 'RAIL_LAUNCH'
PHASE_DISPERSED = 'WIDE_AREA_DISPERSION'
PHASE_RF_SILENT = 'RF_SILENT_DEAD_RECKONING'
PHASE_CONVERGING_360 = 'CONVERGENCE_360'
PHASE_TOT_DESCENT = 'TIME_ON_TARGET_DESCENT'

Vec3T = Tuple[float, float, float]


@dataclass(frozen=True)
class DispersionSlot:
    drone_id: str
    position: Vec3T
    altitude_m: float
    ring_spacing_m: float


@dataclass(frozen=True)
class ConvergenceVector:
    drone_id: str
    azimuth_deg: float
    entry_position: Vec3T
    target_position: Vec3T
    range_m: float
    required_speed_mps: float
    time_on_target_s: float


@dataclass(frozen=True)
class AttritionReportSummary:
    source_path: str
    loaded: bool
    max_killed_tested: int
    mission_complete_rate: float
    reassign_max_s: float


def load_attrition_baseline(repo_root: Optional[str] = None) -> AttritionReportSummary:
    """Load reports/attrition_20_kill6.json (or attrition_20_loss6.json if present)."""
    root = repo_root or os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    candidates = (
        os.path.join(root, 'reports', 'attrition_20_loss6.json'),
        os.path.join(root, 'reports', 'attrition_20_kill6.json'),
    )
    for path in candidates:
        if os.path.isfile(path):
            try:
                with open(path, encoding='utf-8') as stream:
                    data = json.load(stream)
                trials = []
                for section in data.values():
                    if isinstance(section, dict) and isinstance(section.get('trials'), list):
                        trials.extend(section['trials'])
                if trials:
                    max_killed = max(int(t.get('killed', 0)) for t in trials)
                    complete_rate = sum(1 for t in trials if t.get('mission_complete')) / len(trials)
                    reassign_max = max(float(t.get('reassign_max_s', 0.0)) for t in trials)
                    return AttritionReportSummary(
                        source_path=path,
                        loaded=True,
                        max_killed_tested=max_killed,
                        mission_complete_rate=round(complete_rate, 3),
                        reassign_max_s=round(reassign_max, 3),
                    )
            except (OSError, ValueError, KeyError, TypeError):
                continue
    return AttritionReportSummary(
        source_path=candidates[1],
        loaded=False,
        max_killed_tested=6,
        mission_complete_rate=1.0,
        reassign_max_s=0.7,
    )


def detect_rail_launch(acceleration_mps2: Vec3T, threshold_g: float = RAIL_LAUNCH_THRESHOLD_G) -> bool:
    """Return True when total acceleration magnitude exceeds threshold_g (> 2.5g)."""
    ax, ay, az = (float(v) for v in acceleration_mps2)
    accel_g = math.sqrt(ax * ax + ay * ay + az * az) / G0
    return accel_g > float(threshold_g)


class OneWayMissionSubMode:
    """Orchestrates Sub-Mode A2 with strictly disabled RTH/landing."""

    def __init__(
        self,
        target_beacon: Vec3T = (0.0, 0.0, 0.0),
        spacing_m: float = 750.0,
        base_altitude_m: float = 120.0,
        altitude_stagger_m: float = 40.0,
    ) -> None:
        self.submode_id = SUBMODE_A2_ONEWAY_MISSION
        self.trigger = AUTONOMOUS_AIR_LAUNCH
        # Strictly disabled in Sub-Mode A2
        self.rth_enabled = False
        self.landing_enabled = False

        self.spacing_m = max(MIN_DISPERSION_SPACING_M, min(MAX_DISPERSION_SPACING_M, float(spacing_m)))
        self.target_beacon = tuple(float(v) for v in target_beacon)
        self.base_altitude_m = float(base_altitude_m)
        self.altitude_stagger_m = float(altitude_stagger_m)

        self.active = False
        self.phase = PHASE_STANDBY
        self.rf_silent = False
        self.gps_available = True
        self.radio_available = True
        self.nav_mode = 'GPS_MESH'
        self.rf_emissions_enabled = True
        self.leader_id: Optional[str] = None
        self.offline_drone_ids: set[str] = set()
        self.leader_reelection_count = 0
        self.dispersion_slots: Dict[str, DispersionSlot] = {}
        self.convergence_plan: Dict[str, ConvergenceVector] = {}
        self.attrition_baseline = load_attrition_baseline()
        self._ekf_nodes: Dict[str, EKF3] = {}
        self.last_accel_g = 0.0

    # -- strict lockout ----------------------------------------------------------
    def request_rth(self) -> bool:
        """Always refused: RTH is strictly disabled in SUBMODE_A2_ONEWAY_MISSION."""
        return False

    def request_landing(self) -> bool:
        """Always refused: Landing is strictly disabled in SUBMODE_A2_ONEWAY_MISSION."""
        return False

    # -- launch ------------------------------------------------------------------
    def check_rail_launch(self, acceleration_mps2: Vec3T, drone_ids: Sequence[str]) -> bool:
        """Detect > 2.5g rail launch acceleration and activate AUTONOMOUS_AIR_LAUNCH."""
        ax, ay, az = (float(v) for v in acceleration_mps2)
        self.last_accel_g = math.sqrt(ax * ax + ay * ay + az * az) / G0
        if self.last_accel_g > RAIL_LAUNCH_THRESHOLD_G:
            return self.launch(drone_ids, trigger=AUTONOMOUS_AIR_LAUNCH)
        return False

    def launch(self, drone_ids: Sequence[str], trigger: str = AUTONOMOUS_AIR_LAUNCH) -> bool:
        if trigger != AUTONOMOUS_AIR_LAUNCH:
            raise ValueError(f'Sub-Mode A2 requires trigger {AUTONOMOUS_AIR_LAUNCH!r}, got {trigger!r}')
        ids = [str(d) for d in drone_ids if str(d) not in self.offline_drone_ids]
        if not ids:
            return False
        self.active = True
        self.phase = PHASE_RAIL_LAUNCH
        self.rth_enabled = False
        self.landing_enabled = False
        self.leader_id = self._elect_leader(ids)
        self.dispersion_slots = self.compute_dispersion(ids)
        self._ekf_nodes = {
            slot.drone_id: EKF3(slot.position)
            for slot in self.dispersion_slots.values()
        }
        self.phase = PHASE_DISPERSED
        return True

    # -- wide-area 3D dispersion ------------------------------------------------
    def compute_dispersion(self, drone_ids: Sequence[str]) -> Dict[str, DispersionSlot]:
        """Generate 500m-1000m inter-drone wide-area 3D staggered dispersion slots."""
        ids = [str(d) for d in drone_ids]
        n = len(ids)
        if n == 0:
            return {}
        # Guarantee chord distance between neighbours falls within [500m, 1000m]
        if n == 1:
            radius = self.spacing_m
        else:
            radius = self.spacing_m / max(1e-6, 2.0 * math.sin(math.pi / n))
        tx, _, tz = self.target_beacon
        slots: Dict[str, DispersionSlot] = {}
        for idx, drone_id in enumerate(ids):
            angle = (2.0 * math.pi * idx) / n
            alt = self.base_altitude_m + (idx % 4) * self.altitude_stagger_m
            slots[drone_id] = DispersionSlot(
                drone_id=drone_id,
                position=(tx + radius * math.cos(angle), alt, tz + radius * math.sin(angle)),
                altitude_m=alt,
                ring_spacing_m=self.spacing_m,
            )
        return slots

    # -- consensus leader re-election -------------------------------------------
    @staticmethod
    def _elect_leader(
        active_ids: Sequence[str],
        dag_scores: Optional[Dict[str, int]] = None,
    ) -> Optional[str]:
        """Elect the leader using DAG ledger consensus weight / deterministic fallback."""
        if not active_ids:
            return None
        scores = dag_scores or {}
        return max(active_ids, key=lambda did: (int(scores.get(did, 0)), -len(did), did))

    def report_offline(
        self,
        dropped_ids: Iterable[str],
        active_ids: Sequence[str],
        dag_scores: Optional[Dict[str, int]] = None,
    ) -> Optional[str]:
        """Handle 5-6+ drones dropping offline with dynamic leader re-election."""
        for did in dropped_ids:
            self.offline_drone_ids.add(str(did))
        survivors = [str(d) for d in active_ids if str(d) not in self.offline_drone_ids]
        if not survivors:
            self.leader_id = None
            return None
        if self.leader_id is None or self.leader_id in self.offline_drone_ids:
            self.leader_id = self._elect_leader(survivors, dag_scores=dag_scores)
            self.leader_reelection_count += 1
        self.dispersion_slots = self.compute_dispersion(survivors)
        return self.leader_id

    # -- RF-silent / optical & dead-reckoning autonomy --------------------------
    def update_link_state(
        self,
        radio_available: bool,
        gps_available: bool,
        dt: float = 0.1,
        flow_vel: Tuple[float, float] = (0.0, 0.0),
    ) -> str:
        """Automatically switch to ops/gps_dropout.py silent dead-reckoning when links drop."""
        self.radio_available = bool(radio_available)
        self.gps_available = bool(gps_available)
        if not self.radio_available or not self.gps_available:
            self.rf_silent = True
            self.rf_emissions_enabled = False
            self.nav_mode = 'EKF_OPTICAL_FLOW_TERRAIN_DEAD_RECKONING'
            if self.active:
                self.phase = PHASE_RF_SILENT
            for drone_id, estimator in self._ekf_nodes.items():
                estimator.predict((0.0, 0.0, 0.0), dt)
                estimator.update_optical_flow(flow_vel[0], flow_vel[1], quality=0.95)
                estimator.update_gps((0.0, 0.0, 0.0), available=False)
                # Terrain navigation altitude constraint
                alt = self.dispersion_slots.get(drone_id).altitude_m if drone_id in self.dispersion_slots else self.base_altitude_m
                estimator.update_lidar_altitude(alt)
        else:
            self.rf_silent = False
            self.rf_emissions_enabled = True
            self.nav_mode = 'GPS_MESH'
        return self.nav_mode

    def run_gps_dropout_profile(self, n: int = 20, t_end: float = 6.0) -> Dict[str, object]:
        """Delegate validation run to ops.gps_dropout.run_dropout."""
        from ops.gps_dropout import run_dropout

        _, summary = run_dropout(
            n=n,
            t_cut=min(2.0, t_end * 0.25),
            t_restore=max(t_end + 1.0, t_end),
            t_end=t_end,
            dt=0.5,
            spacing=10.0,
            verbose=False,
        )
        return summary

    # -- 360-degree synchronized multi-axis convergence -------------------------
    def plan_360_convergence(
        self,
        drone_ids: Sequence[str],
        target_beacon: Optional[Vec3T] = None,
        radius_m: float = 750.0,
        time_on_target_s: float = 30.0,
    ) -> Dict[str, ConvergenceVector]:
        """Compute 360-degree azimuth multi-axis synchronized terminal descent vectors."""
        if time_on_target_s <= 0:
            raise ValueError('time_on_target_s must be positive')
        target = tuple(float(v) for v in (target_beacon or self.target_beacon))
        self.target_beacon = target
        survivors = [str(d) for d in drone_ids if str(d) not in self.offline_drone_ids]
        n = len(survivors)
        plan: Dict[str, ConvergenceVector] = {}
        tx, ty, tz = target
        for idx, drone_id in enumerate(survivors):
            az_deg = (360.0 * idx) / max(1, n)
            az_rad = math.radians(az_deg)
            entry_alt = ty + self.base_altitude_m + (idx % 3) * self.altitude_stagger_m
            entry = (
                tx + float(radius_m) * math.cos(az_rad),
                entry_alt,
                tz + float(radius_m) * math.sin(az_rad),
            )
            dist = math.sqrt(
                (entry[0] - tx) ** 2 + (entry[1] - ty) ** 2 + (entry[2] - tz) ** 2
            )
            plan[drone_id] = ConvergenceVector(
                drone_id=drone_id,
                azimuth_deg=round(az_deg, 2),
                entry_position=entry,
                target_position=target,
                range_m=round(dist, 3),
                required_speed_mps=round(dist / float(time_on_target_s), 3),
                time_on_target_s=float(time_on_target_s),
            )
        self.convergence_plan = plan
        if self.active:
            self.phase = PHASE_CONVERGING_360
        return plan

    def engage_tot_descent(self) -> bool:
        if not self.active or not self.convergence_plan:
            return False
        self.phase = PHASE_TOT_DESCENT
        return True

    def status_summary(self) -> Dict[str, object]:
        return {
            'submode': self.submode_id,
            'trigger': self.trigger,
            'active': self.active,
            'phase': self.phase,
            'rth_enabled': self.rth_enabled,
            'landing_enabled': self.landing_enabled,
            'rf_silent': self.rf_silent,
            'rf_emissions_enabled': self.rf_emissions_enabled,
            'nav_mode': self.nav_mode,
            'leader_id': self.leader_id,
            'offline_count': len(self.offline_drone_ids),
            'leader_reelections': self.leader_reelection_count,
            'spacing_m': self.spacing_m,
            'convergence_count': len(self.convergence_plan),
            'attrition_baseline_loaded': self.attrition_baseline.loaded,
            'attrition_max_killed': self.attrition_baseline.max_killed_tested,
        }

"""Unit and integration tests for Sub-Mode A1 and Sub-Mode A2."""

from __future__ import annotations

import math
import os
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from plugins.defence.cuas_iff import (
    MultiLayerIFFClassifier,
    TrackClass,
    TrackObservation,
    make_mesh_token,
)
from plugins.defence.intercept_auction import (
    AuctionCandidate,
    MeshInterceptAuction,
    compute_bid_cost,
)
from plugins.defence.pn_interceptor import (
    PNRendezvousController,
    TelemetryChainLogger,
    TruePNGuidance,
)
from plugins.defence.submode_a1 import (
    GCS_COMMAND_LAUNCH,
    PHASE_AUCTION_ASSIGNED,
    PHASE_RENDEZVOUS,
    PHASE_RTH_QUEUED,
    PerimeterMonitorSubMode,
    SUBMODE_A1_PERIMETER_MONITOR,
)
from plugins.defence.submode_a2 import (
    AUTONOMOUS_AIR_LAUNCH,
    PHASE_CONVERGING_360,
    PHASE_RF_SILENT,
    PHASE_TOT_DESCENT,
    OneWayMissionSubMode,
    SUBMODE_A2_ONEWAY_MISSION,
    detect_rail_launch,
)


def test_iff_classifier_strict_lockout():
    clf = MultiLayerIFFClassifier(perimeter_radius_m=50.0)
    now = 1000.0
    friendly = clf.classify(
        TrackObservation(
            track_id='F1',
            position=(5.0, 10.0, 5.0),
            mesh_token=make_mesh_token('F1', now),
            mesh_token_timestamp=now,
            timestamp=now,
        )
    )
    civilian = clf.classify(
        TrackObservation(
            track_id='C1',
            position=(120.0, 20.0, 0.0),
            remote_id_valid=True,
            npnt_valid=True,
            on_transit_corridor=True,
            perimeter_crossed=False,
            timestamp=now,
        )
    )
    unverified = clf.classify(
        TrackObservation(
            track_id='U1',
            position=(10.0, 10.0, 10.0),
            rf_signature_verified=False,
            remote_id_valid=False,
            perimeter_crossed=True,
            timestamp=now,
        )
    )

    assert friendly.classification == TrackClass.FRIENDLY
    assert not clf.authorize_rendezvous(friendly)

    assert civilian.classification == TrackClass.NEUTRAL_CIVILIAN
    assert not clf.authorize_rendezvous(civilian)

    assert unverified.classification == TrackClass.UNVERIFIED_TRACK
    assert clf.authorize_rendezvous(unverified)

    actionable = clf.filter_actionable((friendly, civilian, unverified))
    assert [t.observation.track_id for t in actionable] == ['U1']


def test_mesh_intercept_auction_cost_and_heal_under_1s():
    clf = MultiLayerIFFClassifier()
    tracks = clf.classify_batch([
        TrackObservation(track_id='F1', position=(0.0, 5.0, 0.0), mesh_token=make_mesh_token('F1', 100.0), timestamp=100.0),
        TrackObservation(track_id='U1', position=(10.0, 5.0, 0.0), perimeter_crossed=True, timestamp=100.0),
        TrackObservation(track_id='U2', position=(50.0, 5.0, 0.0), perimeter_crossed=True, timestamp=100.0),
    ])
    candidates = [
        AuctionCandidate('D1', (0.0, 5.0, 0.0), battery_pct=95.0, role_priority=0.0),
        AuctionCandidate('D2', (48.0, 5.0, 0.0), battery_pct=90.0, role_priority=0.0),
        AuctionCandidate('D3', (20.0, 5.0, 20.0), battery_pct=85.0, role_priority=4.0),
        AuctionCandidate('D4', (20.0, 5.0, -20.0), battery_pct=80.0, role_priority=4.0),
    ]
    cost, dist, bat_pen = compute_bid_cost(candidates[0], (10.0, 5.0, 0.0))
    assert math.isclose(cost, dist + bat_pen + candidates[0].role_priority)

    auction = MeshInterceptAuction()
    res = auction.run(candidates, tracks)
    assert set(res.assignments.keys()) == {'U1', 'U2'}
    assert res.assignments['U1'].drone_id == 'D1'
    assert res.assignments['U2'].drone_id == 'D2'
    assert 'F1' in res.rejected_tracks
    assert res.formation_heal.healed_under_1s is True
    assert res.formation_heal.estimated_heal_time_s < 1.0


def test_pn_guidance_and_rendezvous_sha256_and_rth():
    clf = MultiLayerIFFClassifier()
    friendly = clf.classify(
        TrackObservation(track_id='F1', position=(1.0, 5.0, 0.0), mesh_token=make_mesh_token('F1', 100.0), timestamp=100.0)
    )
    unverified = clf.classify(
        TrackObservation(track_id='U1', position=(1.0, 5.0, 0.0), perimeter_crossed=True, timestamp=100.0)
    )
    controller = PNRendezvousController(guidance=TruePNGuidance(gain_n=4.0, max_g=6.0, rendezvous_radius_m=1.5))

    with pytest.raises(PermissionError):
        controller.step('D1', (0.0, 5.0, 0.0), (5.0, 0.0, 0.0), friendly)

    # Closing maneuver at > 1.5m clamps properly
    far_track = clf.classify(
        TrackObservation(track_id='U2', position=(30.0, 5.0, 2.0), velocity=(0.0, 0.0, 3.0), perimeter_crossed=True, timestamp=100.0)
    )
    cmd_far, _, _ = controller.step('D1', (0.0, 5.0, 0.0), (15.0, 0.0, 0.0), far_track)
    assert cmd_far.g_load <= 6.0 + 1e-6
    assert not cmd_far.rendezvous_complete

    # Rendezvous < 1.5m completes, logs SHA-256 event, and enqueues landing_queue
    cmd_done, _, _ = controller.step('D1', (0.0, 5.0, 0.0), (5.0, 0.0, 0.0), unverified)
    assert cmd_done.rendezvous_complete is True
    assert 'U1' in controller.completed_tracks
    assert len(controller.landing_queue) == 1
    assert controller.telemetry_log.verify_integrity() is True


def test_submode_a1_end_to_end():
    sub = PerimeterMonitorSubMode()
    assert sub.submode_id == SUBMODE_A1_PERIMETER_MONITOR
    assert sub.launch(GCS_COMMAND_LAUNCH) is True

    drones = [
        SimpleNamespace(id=1, position=(0.0, 5.0, 0.0), battery=95.0, state='flying'),
        SimpleNamespace(id=2, position=(10.0, 5.0, 10.0), battery=90.0, state='flying'),
    ]
    obs = [
        TrackObservation(track_id='U1', position=(5.0, 5.0, 0.0), perimeter_crossed=True, timestamp=100.0),
    ]
    res = sub.process_tracks(obs, drones)
    assert sub.phase == PHASE_AUCTION_ASSIGNED
    assert 'U1' in res.assignments

    states = {'1': ((4.2, 5.0, 0.0), (5.0, 0.0, 0.0))}
    sub.step_guidance(states)
    assert sub.phase == PHASE_RTH_QUEUED
    snap = sub.snapshot()
    assert snap.rth_enabled is True
    assert snap.landing_queue_active is True
    assert snap.telemetry_chain_valid is True
    assert snap.rth_queue_length == 1


def test_submode_a2_rail_launch_dispersion_silence_and_360_tot():
    assert detect_rail_launch((0.0, 10.0, 0.0)) is False  # ~1.02g
    assert detect_rail_launch((0.0, 30.0, 0.0)) is True   # ~3.06g

    sub = OneWayMissionSubMode(target_beacon=(100.0, 0.0, -50.0), spacing_m=750.0)
    assert sub.submode_id == SUBMODE_A2_ONEWAY_MISSION
    assert sub.rth_enabled is False
    assert sub.landing_enabled is False
    assert sub.request_rth() is False
    assert sub.request_landing() is False

    ids = [f'D{i}' for i in range(20)]
    assert sub.check_rail_launch((0.0, 28.0, 0.0), ids) is True
    assert sub.trigger == AUTONOMOUS_AIR_LAUNCH
    assert 500.0 <= sub.spacing_m <= 1000.0
    assert len(sub.dispersion_slots) == 20
    assert sub.attrition_baseline.loaded is True

    # Simulate 6 drones offline -> leader re-election & survivor dispersion
    dropped = [sub.leader_id] + [d for d in ids if d != sub.leader_id][:5]
    new_leader = sub.report_offline(dropped, ids)
    assert new_leader is not None and new_leader not in dropped
    assert sub.leader_reelection_count >= 1
    assert len(sub.dispersion_slots) == 14

    # RF/GNSS blackout -> silent EKF + optical flow + terrain dead-reckoning
    nav_mode = sub.update_link_state(radio_available=False, gps_available=False, dt=0.1, flow_vel=(2.0, 1.0))
    assert sub.rf_silent is True
    assert sub.rf_emissions_enabled is False
    assert sub.phase == PHASE_RF_SILENT
    assert 'EKF' in nav_mode

    # 360-degree synchronized convergence & TOT descent
    survivors = [d for d in ids if d not in dropped]
    plan = sub.plan_360_convergence(survivors, target_beacon=(100.0, 0.0, -50.0), radius_m=750.0, time_on_target_s=30.0)
    assert len(plan) == len(survivors)
    assert sub.phase == PHASE_CONVERGING_360
    assert all(math.isclose(v.time_on_target_s, 30.0) for v in plan.values())
    assert sub.engage_tot_descent() is True
    assert sub.phase == PHASE_TOT_DESCENT

import math
import sys
from pathlib import Path

import pytest

try:
    from ursina import Vec3
except ImportError:
    sys.path.insert(0, str(Path(__file__).with_name('ursina_stub')))
    from ursina import Vec3

import plugins
from blackbox_alert import CAUSES, FREEFALL_MOTOR_FAIL, KIND, LEAD_S
from ops.engine import OpsConfig
from ops.headless import make_swarm, run, tick


@pytest.mark.parametrize('cause', CAUSES)
def test_last_gasp_is_encrypted_and_survives_cut_ground_link(cause):
    cfg = OpsConfig(comm_range=7.0, ground_range=3.0, speed=4.0, home_latlon=(1.0, 2.0))
    eng, drones = make_swarm(3, cfg=cfg, height=5.0, wind=False)
    eng.mesh.loss = 0.0
    for drone, x in zip(drones, (12, 6, 0)):
        drone.position = drone.estimated_position = Vec3(x, 5, 0)
        drone.nav.s[0], drone.nav.s[1] = x, 0
        drone.state = 'flying'
    source = drones[0]
    source.gnss_denied = cause == FREEFALL_MOTOR_FAIL
    eng.cut_ground_link()
    assert eng.blackbox.inject(source, cause)
    shutdown = eng.blackbox.faults['0'].shutdown

    while not eng.blackbox.outbox:
        tick(eng, 0.05)
    _, packet = next(iter(eng.blackbox.outbox.values()))
    assert packet['kind'] == KIND and packet['sig']
    assert set(packet['body']) == {'sealed'}
    assert cause not in packet['body']['sealed']
    run(eng, 1.0, dt=0.05)
    assert source.state == 'destroyed' and not eng.blackbox.delivered

    eng.cut_ground_link(False)
    run(eng, 0.7, dt=0.05)
    alert, = eng.blackbox.delivered.values()
    assert alert['cause'] == cause and alert['relay'] == '2'
    assert alert['frame'] and len(alert['frame_sha256']) == 64
    assert alert['battery_pct'] > 0
    assert math.isclose(shutdown - alert['captured_at'], LEAD_S, abs_tol=1e-9)
    assert alert['vio_xyz'][1] == alert['sim_xyz'][1]
    assert (alert['gps'] is None) == source.gnss_denied


def _mission(sector):
    spec = next((p for p in plugins.discover('CIVILIAN').values() if p.sector == sector), None)
    if spec is None:
        pytest.skip(f'{sector} is outside this build')
    cfg = OpsConfig(speed=4, wp_tol=0.7, sep_radius=1.5, detect_range=2.5, swath=4)
    eng, drones = make_swarm(4, seed=4, wind=False, cfg=cfg, profile='CIVILIAN', height=5, spacing=4)
    plugins.launch(eng, spec.id, operational=True, rect=(-12, -12, 12, 12), route=((-12, 0), (12, 0)),
                   polyline=((-10, 0), (0, 0), (10, 0)),
                   footprint=((-12, -12), (12, -12), (12, 12), (-12, 12), (-12, -12)),
                   n_drones=4, swath=4)
    return eng, drones


def test_delivery_upload_uses_distinct_drop_points_and_returns():
    eng, drones = _mission('delivery')
    assert len(eng.agents['0'].mission['corridors']) == len(drones)
    run(eng, 55)
    releases = {d.mission_data['parcel_release'] for d in drones}
    assert {name for name, _, _ in releases} == {f'Drop-Point {letter}' for letter in 'ABCD'}
    assert all(d.state == 'landed' for d in drones)


def test_sprays_only_diseased_cells_and_resumes_cursor_after_refill():
    eng, drones = _mission('agri')
    run(eng, 120)
    events = [event for _, _, event in eng.events]
    returns = {event.split('|')[1] for event in events if event.startswith('REFILL_RTH')}
    resumes = {event.split('|')[1] for event in events if event.startswith('REFILL_COMPLETE')}
    assert returns and returns == resumes
    sprays = [cell for d in drones for cell, _, _ in d.mission_data['spot_sprays']]
    assert len(sprays) == len(set(sprays))
    assert all((int(i) + 3 * int(j)) % 5 in (1, 3) for i, j in (cell.split(':') for cell in sprays))
    assert all(d.state == 'landed' for d in drones)


@pytest.mark.parametrize(('sector', 'kind'), [('railway', 'rail_defect'), ('utilities', 'gas_leak')])
def test_convoy_confirms_one_close_up_and_completes_patrol(sector, kind):
    eng, drones = _mission(sector)
    aid = eng.spawn_anomaly((0, 0), kind)
    run(eng, 65)
    captures = [event for _, _, event in eng.events if event == f'CLOSE_UP_CAPTURE|{aid}']
    assert len(captures) == 1
    done, total = eng.tasks_progress()
    assert done == total > 0 and all(d.state == 'landed' for d in drones)


def test_rescue_reaches_gcs_and_medical_drone():
    eng, drones = _mission('rescue')
    aid = eng.spawn_anomaly((0.2, 0.1), 'survivor')
    run(eng, 90)
    assert aid in eng.workflow.gcs_confirmed
    assignment, = [d.mission_data['sar_assignment'] for d in drones if 'sar_assignment' in d.mission_data]
    assert assignment['pos'] == [0.2, 0.1]
    assert any(event == f'MEDICAL_RENDEZVOUS|{aid}' for _, _, event in eng.events)


@pytest.mark.parametrize(('sector', 'kind'), [('mining', 'structural_crack'), ('building_inspection', 'crack')])
def test_mapping_verifies_boundary_after_survey(sector, kind):
    eng, drones = _mission(sector)
    eng.spawn_anomaly((0, 0), kind)
    run(eng, 85)
    for drone in drones:
        samples = drone.mission_data['survey_samples']
        boundary = drone.mission_data['boundary_verified']
        terrain = drone.mission_data['terrain_points']
        assert len({round(y, 2) for _, y, _ in terrain}) > 1
        assert len({round(y) for _, y, _ in samples}) >= 2
        assert max(y for _, y, _ in boundary) < max(y for _, y, _ in samples)
        assert drone.state == 'landed'

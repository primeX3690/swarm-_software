from pathlib import Path
from tempfile import TemporaryDirectory

from ursina import Vec3

import plugins
from hw.vision import Detection
from ops.headless import make_swarm
from perception_plugin import SectorPerceptionEngine, SwarmMode, load_sector_model


def test_simulated_sensors_work_without_a_model():
    engine = SectorPerceptionEngine({
        'hotspot': ('HOTSPOT', 'THERMAL', True),
        'stress': ('STRESS', 'NDVI', False),
    })
    assert engine.detect_frame(None) == []
    engine.sense((0, 1, 0), 0.0)
    measured = engine.sense((2, 1, 1), 0.5, obstacles=[((5, 1, 1), 1.0)])
    assert measured.velocity == (4.0, 2.0)
    assert measured.depth_vectors == ((2.0, 0.0, 0.0),)
    assert measured.nearest_depth == 2.0
    assert engine.observe('hotspot', (1, 0), 2.0).priority
    assert engine.observe('hotspot', (1, 0), 2.0, {'temperature_c': 26.0}) is None
    assert engine.observe('stress', (1, 0), 2.0).reading < 0.30
    assert engine.observe('stress', (1, 0), 2.0, {'red': 0.1, 'nir': 0.8}) is None
    assert engine.observe('hotspot', (3, 0), 2.0) is None


def _inspection_sector():
    for spec in plugins.discover().values():
        for kind, (label, _, priority) in spec.extra.get('perception', {}).items():
            if priority:
                return spec, kind, label
    return None


def test_optional_weights_adapter_filters_to_sector_classes():
    selected = _inspection_sector()
    if selected is None:
        return
    spec, kind, label = selected

    class Adapter:
        def detect(self, frame):
            assert frame == 'sample'
            return [Detection(kind, 0.95, (1, 2, 3, 4)), Detection('out_of_sector', 1.0, (0, 0, 1, 1))]

    with TemporaryDirectory() as folder:
        for suffix in ('.onnx', '.pt'):
            weights = Path(folder) / f'model{suffix}'
            weights.write_bytes(b'mock weights')
            engine = load_sector_model(spec.id, weights, model_loader=lambda path: Adapter() if path == weights else None)
            assert engine.detect_frame('sample') == [Detection(label, 0.95, (1, 2, 3, 4))]


def test_mode_switch_and_inspection_handoff_over_offline_mesh():
    selected = _inspection_sector()
    if selected is None:
        return
    spec, kind, label = selected
    engine, drones = make_swarm(2, wind=False)
    engine.mesh.loss = 0.0
    for d in drones:
        d.state = 'flying'
        d.position.y = d.target_flight_height
    mission = {'id': 'inspection', 'plugin_id': spec.id, 'kind': 'corridor',
               'polyline': [[-20.0, -20.0], [30.0, 30.0]], 'n_strips': 2, 'passes': 2}
    engine.cut_ground_link()
    assert engine.upload_mission(mission, onboard=True)
    inspector = engine.agents['0']
    neighbor = engine.agents['1']
    for _ in range(15):
        engine.step(0.10)
    assert inspector.perception.peer_samples
    engine.set_swarm_mode(SwarmMode.EDGE)
    assert not inspector.perception.peer_samples
    assert not any(message['kind'] == 'PERCEPTION_SAMPLE' for _, _, message in engine.mesh.q)
    target = inspector.my[0]
    inspector.ts[target]['progress'] = 1
    drones[0].velocity = Vec3(5, 0, 0)
    aid = engine.spawn_anomaly((drones[0].position.x, drones[0].position.z), kind)
    engine.step(0.10)
    assert inspector.perception.active(engine.t)
    assert inspector.perception.inspection.tasks == (target,)
    assert drones[0].velocity.x < 5.0
    assert f'Inspecting {label}' in inspector.perception.status(engine.t)[1]
    for _ in range(10):
        engine.step(0.10)
    assert target in neighbor.my
    assert neighbor.ts[target]['progress'] >= 1
    assert 'Grid handed off to D1' in inspector.perception.status(engine.t)[1]
    for _ in range(10):
        engine.step(0.10)
    report = next(report for report in drones[1].mission_data['reports'] if report['aid'] == aid)
    assert report['label'] == label and report['confidence'] >= 0.88
    assert len(report['loc']) == 2
    assert not inspector.perception.active(engine.t)
    assert not inspector.perception.peer_samples

import json
import os
import sys

from fastapi.testclient import TestClient

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, ROOT)

from gcs_dashboard.app import create_app


def _manifest(path):
    payload = {
        'schema_version': 1,
        'package_name': 'test-civilian-mining',
        'mode': 'CIVILIAN',
        'sector': 'mining',
        'plugin_id': 'civil.mining',
        'ai_slot': 'mining_ai',
        'model_path': 'plugins/civilian/models/mining/best.pt',
        'actions': ['Survey split', 'Slope scan', 'Battery relay'],
    }
    path.write_text(json.dumps(payload), encoding='utf-8')
    return payload


def test_dashboard_serves_manifest_and_scales_telemetry_batch(tmp_path):
    manifest_path = tmp_path / 'manifest.json'
    manifest = _manifest(manifest_path)
    app = create_app(manifest_path, tmp_path / 'events.sqlite3')
    with TestClient(app) as client:
        assert client.get('/api/manifest').json() == manifest
        drones = [
            {
                'drone_id': f'D{i}',
                'x': i * 2,
                'z': i * -1,
                'battery': 100 - i,
                'mode': 'LINK_ACTIVE' if i % 2 else 'EDGE_AUTONOMOUS',
            }
            for i in range(60)
        ]
        response = client.post('/api/telemetry/batch', json={'drones': drones})
        assert response.status_code == 200 and response.json()['accepted'] == 60
        assert len(client.get('/api/state').json()['drones']) == 60


def test_dashboard_persists_deduplicated_vision_events_and_queues_review_actions(tmp_path):
    manifest_path = tmp_path / 'manifest.json'
    _manifest(manifest_path)
    app = create_app(manifest_path, tmp_path / 'events.sqlite3')
    event = {'event_id': 'vision-1', 'drone_id': 'D2', 'event_type': 'detection', 'label': 'slope_change'}
    with TestClient(app) as client:
        response = client.post('/api/detections/batch', json={'events': [event, event]})
        assert response.status_code == 200 and response.json()['accepted'] == ['vision-1']
        assert client.get('/api/state').json()['detections'] == [event]
        action = client.post('/api/actions/2').json()
        assert action['label'] == 'Slope scan' and action['requires_operator_review']
        assert client.post('/api/actions/4').status_code == 404


def test_dashboard_websocket_receives_live_telemetry(tmp_path):
    manifest_path = tmp_path / 'manifest.json'
    _manifest(manifest_path)
    app = create_app(manifest_path, tmp_path / 'events.sqlite3')
    with TestClient(app) as client:
        with client.websocket_connect('/ws') as socket:
            assert socket.receive_json()['type'] == 'snapshot'
            response = client.post('/api/telemetry', json={
                'drone_id': 'D7', 'x': 1, 'z': 2, 'battery': 87, 'mode': 'LINK_ACTIVE',
            })
            assert response.status_code == 200
            message = socket.receive_json()
            assert message['type'] == 'telemetry' and message['drone']['drone_id'] == 'D7'


def test_emergency_publisher_reuses_durable_gcs_events(tmp_path, monkeypatch):
    from gcs_dashboard.publisher import TelemetryPublisher

    manifest_path = tmp_path / 'manifest.json'
    _manifest(manifest_path)
    app = create_app(manifest_path, tmp_path / 'events.sqlite3')
    alert = {'id': 'EMERGENCY:7:one', 'drone': '7', 'cause': 'FREEFALL_MOTOR_FAIL', 'frame': 'EV-7-1',
             'relay': '2', 'battery_pct': 52.7, 'vio_xyz': [1.5, 2.0, 4.5], 'gps': None}
    with TestClient(app) as client:
        publisher = TelemetryPublisher('http://localhost:8000', interval_s=60.0)
        try:
            monkeypatch.setattr(publisher, '_post', lambda path, payload: client.post(path, json=json.loads(payload)).json())
            publisher.submit_emergencies([alert])
            publisher._publish_emergencies(tuple(publisher._emergencies.values()))
            publisher.submit_emergencies([alert])
            assert not publisher._emergencies
            event, = client.get('/api/state').json()['detections']
            assert event['event_type'] == 'emergency_burst'
            assert event['label'] == alert['cause'] and event['frame'] == alert['frame']
        finally:
            publisher.close()

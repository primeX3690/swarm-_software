"""Stream a headless, sector-locked SITL swarm into the GCS telemetry API."""

import argparse
import json
import math
import os
import time
from urllib.request import Request, urlopen


def _post_telemetry(url, engine):
    drones = []
    mode = 'LINK_ACTIVE' if engine.ground_link_up else 'EDGE_AUTONOMOUS'
    for drone in engine.drones:
        if drone.state == 'destroyed':
            continue
        drones.append({
            'drone_id': str(drone.id),
            'x': float(drone.position.x),
            'z': float(drone.position.z),
            'battery': float(drone.battery),
            'mode': mode,
            'state': drone.state,
            'roll': math.degrees(float(getattr(drone, 'attitude', (0.0, 0.0, 0.0))[0])),
            'pitch': math.degrees(float(getattr(drone, 'attitude', (0.0, 0.0, 0.0))[1])),
            'yaw': math.degrees(float(getattr(drone, 'attitude', (0.0, 0.0, 0.0))[2])),
        })
    request = Request(
        url.rstrip('/') + '/api/telemetry/batch',
        data=json.dumps({'drones': drones}, allow_nan=False).encode('utf-8'),
        headers={'Content-Type': 'application/json'},
        method='POST',
    )
    with urlopen(request, timeout=5.0) as response:
        result = json.loads(response.read().decode('utf-8'))
    if result.get('accepted') != len(drones):
        raise RuntimeError(f"GCS accepted {result.get('accepted')} of {len(drones)} telemetry records")
    return len(drones)


def run_sitl(manifest_path, gcs_url='http://127.0.0.1:8000', seconds=60, drones=8, seed=31,
             realtime=False):
    from gcs_dashboard.app import _load_manifest

    manifest_path = os.path.abspath(manifest_path)
    manifest = _load_manifest(manifest_path)
    os.environ['SWARMOS_BUILD_MODE'] = manifest['mode']
    os.environ['SWARMOS_SECTORS'] = manifest['sector']

    import plugins
    from ops.headless import make_swarm, tick

    plugin_id = manifest['plugin_id']
    spec = plugins.get(plugin_id)
    engine, fleet = make_swarm(drones, seed=seed, profile=manifest['mode'])
    spec.configure(engine) if spec.configure else None
    mission = spec.mission(n_drones=drones)
    if not engine.upload_mission(dict(mission, plugin_id=spec.id)):
        raise RuntimeError(f'could not upload the SITL mission for {plugin_id}')

    step = 0.1
    elapsed = 0.0
    next_publish = 0.0
    sent = 0
    while elapsed < seconds:
        tick(engine, step)
        elapsed += step
        if elapsed >= next_publish:
            sent += _post_telemetry(gcs_url, engine)
            next_publish += 1.0
        if realtime:
            time.sleep(step)
    print(f'SITL complete: mode={manifest["mode"]} sector={manifest["sector"]} '
          f'drones={len(fleet)} telemetry_records={sent} tasks={engine.tasks_progress()}')
    return engine


def main():
    parser = argparse.ArgumentParser(description='Run headless SITL and publish live GCS telemetry')
    parser.add_argument('--manifest', required=True)
    parser.add_argument('--gcs-url', default='http://127.0.0.1:8000')
    parser.add_argument('--seconds', type=float, default=60)
    parser.add_argument('--drones', type=int, default=8)
    parser.add_argument('--seed', type=int, default=31)
    parser.add_argument('--realtime', action='store_true',
                        help='pace simulation at real time instead of running as fast as possible')
    args = parser.parse_args()
    if args.seconds <= 0 or not 1 <= args.drones <= 500:
        parser.error('--seconds must be positive and --drones must be between 1 and 500')
    run_sitl(args.manifest, args.gcs_url, args.seconds, args.drones, args.seed, args.realtime)


if __name__ == '__main__':
    main()

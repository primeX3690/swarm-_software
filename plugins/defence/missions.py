"""Defence-only, non-kinetic perimeter inspection planning and telemetry helpers."""

import hashlib
import hmac
import json
import math
from collections import deque

from config import HOP_KEY
from plugins import PluginSpec, register


SECTOR = 'high_risk_perimeter'
ACTION_LABELS = (
    'Lead scout hazard map',
    'Signal-safe route map',
    'Inspection waypoint auction',
)


def action_labels(sector):
    return ACTION_LABELS


class PerimeterCoordinator:
    def __init__(self, history_limit=128, group_key=HOP_KEY):
        if history_limit < 1:
            raise ValueError('history_limit must be positive')
        self._history = deque(maxlen=history_limit)
        self.group_key = bytes(group_key)
        if not self.group_key:
            raise ValueError('group_key must not be empty')

    @staticmethod
    def lead_scout(nodes, forward=(1.0, 0.0, 0.0)):
        direction = _unit(forward)
        eligible = [n for n in nodes if getattr(n, 'state', 'flying') == 'flying']
        if not eligible:
            return None
        return max(eligible, key=lambda n: (
            _dot(_position(n), direction), float(getattr(n, 'battery', 0.0)), str(n.id)
        ))

    def record(self, node_id, event, payload, timestamp):
        if not event:
            raise ValueError('event must not be empty')
        self._history.append({
            'node_id': str(node_id), 'event': str(event),
            'payload': payload, 'timestamp': float(timestamp),
        })

    @staticmethod
    def map_hazards(reports):
        mapped = []
        for report in reports:
            position = tuple(map(float, report['position']))
            if len(position) != 3:
                raise ValueError('hazard position must be three-dimensional')
            mapped.append({
                'kind': str(report['kind']),
                'position': position,
                'radius': max(0.0, float(report.get('radius', 0.0))),
            })
        return tuple(mapped)

    def emergency_burst(self, link_lost=False, node_lost=False, limit=16):
        if not (link_lost or node_lost):
            return None
        records = list(self._history)[-max(1, int(limit)):]
        body = json.dumps(records, sort_keys=True, separators=(',', ':'), default=str).encode()
        return {
            'kind': 'BLACKBOX_BURST',
            'trigger': 'LINK_LOSS' if link_lost else 'NODE_LOSS',
            'records': records,
            'mac': hmac.new(self.group_key, body, hashlib.sha256).hexdigest(),
        }


def _position(node):
    p = getattr(node, 'position', node)
    if hasattr(p, 'x'):
        return float(p.x), float(p.y), float(p.z)
    values = tuple(map(float, p))
    return (values[0], values[1], values[2] if len(values) > 2 else 0.0)


def _unit(vector):
    v = tuple(map(float, vector))
    length = math.sqrt(sum(x * x for x in v))
    if length <= 1e-12:
        raise ValueError('direction vector must be non-zero')
    return tuple(x / length for x in v)


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def signal_geofences(samples, threshold_dbm=-85.0, radius_m=12.0):
    """Convert low-RSSI samples into local spherical avoidance volumes."""
    if radius_m <= 0:
        raise ValueError('radius_m must be positive')
    return tuple({
        'center': tuple(sample['position']),
        'radius': float(radius_m),
        'rssi_dbm': float(sample['rssi_dbm']),
    } for sample in samples if float(sample['rssi_dbm']) <= threshold_dbm)


def route_around_geofences(start, goal, geofences, margin_m=3.0):
    """Return a short deterministic polyline avoiding sampled low-signal volumes."""
    start, goal = tuple(map(float, start)), tuple(map(float, goal))
    volumes = tuple(geofences)
    if not volumes:
        return (start, goal)
    for volume in volumes:
        center = tuple(map(float, volume['center']))
        radius = (float(volume['radius']) + margin_m) * 1.6
        # A midpoint detour along one of six axes; reject candidates still within a volume.
        candidates = []
        for axis in range(3):
            for sign in (-1.0, 1.0):
                p = list(center)
                p[axis] += sign * radius
                candidates.append(tuple(p))
        def clear(point):
            return all(sum((point[i] - v['center'][i]) ** 2 for i in range(3)) >=
                       (float(v['radius']) + margin_m) ** 2 for v in volumes)
        valid = [point for point in candidates if clear(point) and
                 _segment_clear(start, point, volumes, margin_m) and
                 _segment_clear(point, goal, volumes, margin_m)]
        if not valid:
            continue
        waypoint = min(valid, key=lambda p: _distance(start, p) + _distance(p, goal))
        return start, waypoint, goal
    raise RuntimeError('route intersects a signal geofence')


def _distance(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def _segment_clear(a, b, volumes, margin):
    delta = tuple(b[i] - a[i] for i in range(3))
    denom = sum(v * v for v in delta)
    for volume in volumes:
        center = tuple(volume['center'])
        t = 0.0 if denom <= 1e-12 else max(0.0, min(1.0,
            sum((center[i] - a[i]) * delta[i] for i in range(3)) / denom))
        closest = tuple(a[i] + t * delta[i] for i in range(3))
        if _distance(closest, center) < float(volume['radius']) + margin:
            return False
    return True


def auction_inspection_waypoints(nodes, waypoints):
    """Round-based deterministic bidding; each node and waypoint wins at most once."""
    available = {str(n.id): {'position': _position(n), 'battery': float(getattr(n, 'battery', 0.0))}
                 for n in nodes if getattr(n, 'state', 'flying') == 'flying'}
    tasks = [(str(i), tuple(map(float, point))) for i, point in enumerate(waypoints)]
    assignments = {}
    while tasks and available:
        proposals = {}
        for node_id, data in available.items():
            cost, task_id = min(
                (_distance(data['position'], point) + max(0.0, 100.0 - data['battery']) * 0.1,
                 task_id)
                for task_id, point in tasks
            )
            proposals.setdefault(task_id, []).append((cost, node_id))
        winners = []
        for task_id in sorted(proposals):
            _, node_id = min(proposals[task_id])
            winners.append((task_id, node_id))
        if not winners:
            break
        for task_id, node_id in winners:
            assignments[task_id] = node_id
            available.pop(node_id)
        won = {task_id for task_id, _ in winners}
        tasks = [task for task in tasks if task[0] not in won]
    return assignments


def perform_sector_action(sector, action_number, drones, bounds):
    coordinator = PerimeterCoordinator()
    if action_number == 1:
        scout = coordinator.lead_scout(drones)
        reports = [report for drone in drones
                   for report in getattr(drone, 'hazard_reports', ())]
        return {
            'lead_scout': str(scout.id) if scout is not None else None,
            'hazards': coordinator.map_hazards(reports),
        }
    if action_number == 2:
        samples = [{'position': _position(d), 'rssi_dbm': float(getattr(d, 'rssi_dbm', -50.0))}
                   for d in drones]
        volumes = signal_geofences(samples)
        start = _position(drones[0]) if drones else (0.0, 0.0, 0.0)
        goal = (float(bounds[2]), start[1], float(bounds[3]))
        return {'geofences': volumes, 'route': route_around_geofences(start, goal, volumes)}
    if action_number == 3:
        x0, z0, x1, z1 = map(float, bounds)
        waypoints = tuple((x0 + (i + 1) * (x1 - x0) / (len(drones) + 1),
                           0.0,
                           z0 + (z1 - z0) / 2.0) for i in range(len(drones)))
        return auction_inspection_waypoints(drones, waypoints)
    raise ValueError('action_number must be 1, 2 or 3')


def mission(rect=(-100, -60, 100, 60), n_drones=6, swath=15.0, **_):
    return {
        'kind': 'area_coverage', 'rect': list(rect), 'n_strips': n_drones,
        'swath': swath, 'usecase': 'high_risk_perimeter_inspection',
    }


register(PluginSpec(
    sector=SECTOR, id='def.high_risk_perimeter', group='defence',
    title='High-risk perimeter inspection',
    summary='Simulation-only hazard scouting, signal-quality mapping and one-to-one inspection waypoint allocation.',
    mission=mission, requires=('camera', 'radio'), optional=('lidar', 'thermal'),
    frames=('small_quad', 'medium_hex'), anomaly_kinds=('hazard', 'signal_degradation', 'inspection_issue'),
    max_alt_m=120.0, extra={
        'simulation_diagnostics': {
            'hazard': ('SITE_HAZARD', 'DEPTH', False),
            'inspection_issue': ('SITE_INSPECTION_ISSUE', 'VISION', False),
        },
        'ai_slot': 'high_risk_perimeter_ai',
        'actions': ACTION_LABELS,
        'detection_classes': ('hazard', 'signal_degradation', 'inspection_issue'),
    },
    notes='Planning outputs and telemetry records are advisory; no hardware actuation is provided.',
))

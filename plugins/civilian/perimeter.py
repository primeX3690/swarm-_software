"""Perimeter security: shipyards, ports, solar farms, industrial sites. Intruder response = ONE drone shadows + alerts (no surround/containment)."""
from plugins import PluginSpec, register

SECTOR = 'security'


def configure(engine):
    engine.responder_slots = 1                      # civilian: single shadow + alert, security staff respond
    engine.cfg.standoff = max(engine.cfg.standoff, 15.0)


def mission(polyline=((-100, -80), (100, -80), (100, 80), (-100, 80), (-100, -80)), n_drones=6, passes=2, **_):
    pts = [list(p) for p in polyline]
    return {'kind': 'corridor', 'polyline': pts, 'n_strips': n_drones, 'passes': passes, 'usecase': 'perimeter'}


register(PluginSpec(
    sector=SECTOR, id='civil.perimeter', group='civilian', title='Shipyard / port / site perimeter patrol',
    summary='Closed perimeter split among drones, continuous patrol; intruder => one drone shadows at standoff and alerts guards.',
    mission=mission, configure=configure, requires=('camera_rgb', 'thermal'), optional=('rtk',), frames=('small_quad', 'medium_hex'),
    anomaly_kinds=('intruder', 'gate_open', 'fire'), max_alt_m=120.0,
    extra={
        'perception': {
            'gate_open': ('PERIMETER_GATE_OPEN', 'VISION', True),
            'fire': ('THERMAL_FIRE_HOTSPOT', 'THERMAL', True),
        },
        'ai_slot': 'security_ai',
        'actions': ('Perimeter split', 'Cooperative perimeter scan', 'Battery relay'),
        'detection_classes': ('person', 'vehicle', 'perimeter_intrusion'),
    }))

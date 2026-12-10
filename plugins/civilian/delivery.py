"""DELIVERY sector: depot -> drop-point corridor flights with a reserved return leg (parcel/medical logistics)."""
from plugins import PluginSpec, register

SECTOR = 'delivery'


def mission(route=((0, 0), (120, 60)), n_drones=4, passes=1, **_):
    return {'kind': 'corridor', 'polyline': [list(p) for p in route], 'n_strips': n_drones, 'passes': passes, 'usecase': 'delivery'}


register(PluginSpec(
    sector=SECTOR, id='civil.delivery', group='civilian', title='Parcel / medical delivery',
    summary='Parallel delivery lanes between depot and drop zone; payload release only inside a verified drop zone; battery-aware relief for the return leg.',
    mission=mission, workflow='delivery.Delivery', requires=('camera_rgb', 'payload_bay'), optional=('rtk', 'parachute'), frames=('medium_hex', 'vtol_wing'),
    anomaly_kinds=('drop_zone_blocked', 'person_in_zone', 'weather_abort'), max_alt_m=120.0,
    extra={
        'perception': {
            'drop_zone_blocked': ('DROP_ZONE_BLOCKED', 'DEPTH', True),
        },
        'ai_slot': 'delivery_ai',
        'actions': ('Route-zone split', 'Route / landing scan', 'Battery relay'),
        'detection_classes': ('landing_pad', 'obstruction', 'person', 'vehicle'),
    },
    notes='Custom AI slot delivery_ai (landing-zone safety classifier). BVLOS needs regulator approval; payload-bay hardware is outside this repo.'))

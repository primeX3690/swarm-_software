"""Search & Rescue (flood / landslide / missing person): fine-swath coverage, thermal anomaly = possible survivor."""
from plugins import PluginSpec, register

SECTOR = 'rescue'


def mission(rect=(-100, -60, 100, 60), n_drones=8, swath=8.0, **_):
    return {'kind': 'area_coverage', 'rect': list(rect), 'n_strips': n_drones, 'swath': swath, 'usecase': 'sar'}


register(PluginSpec(
    sector=SECTOR, id='civil.sar', group='civilian', title='Search & rescue sweep',
    summary='Dense sweep with thermal camera; every anomaly is geo-tagged, photo-hashed into the ledger and relayed over the mesh.',
    mission=mission, workflow='rescue.Rescue', requires=('thermal',), optional=('loudspeaker', 'drop_kit'), frames=('small_quad', 'medium_hex'),
    anomaly_kinds=('survivor', 'heat_signature', 'vehicle'), max_alt_m=120.0,
    extra={
        'perception': {
            'survivor': ('THERMAL_TARGET', 'THERMAL', True),
            'heat_signature': ('THERMAL_HOTSPOT', 'THERMAL', True),
        },
        'ai_slot': 'rescue_ai',
        'sensor': 'thermal',
        'actions': ('Voronoi search split', 'Thermal multi-angle scan', 'Rescue / relay review'),
        'detection_classes': ('survivor', 'person', 'heat_signature'),
    },
    notes='Works with no internet (offline mesh); reports reach the gateway/base when any drone has uplink or returns.'))

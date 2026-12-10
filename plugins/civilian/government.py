"""GOVERNMENT sector (municipal / civil authority): encroachment & illegal construction survey, road/drain condition, flood-extent mapping."""
from plugins import PluginSpec, register

SECTOR = 'government'


def mission(rect=(-120, -80, 120, 80), n_drones=6, swath=18.0, **_):
    return {'kind': 'area_coverage', 'rect': list(rect), 'n_strips': n_drones, 'swath': swath, 'usecase': 'government'}


register(PluginSpec(
    sector=SECTOR, id='civil.government', group='civilian', title='Municipal / government area survey',
    summary='Ward/zone survey split among drones; encroachment, illegal construction, road damage and blocked drains are geo-tagged with photo hashes for the officer.',
    mission=mission, requires=('camera_rgb',), optional=('thermal', 'rtk', 'lidar'), frames=('small_quad', 'vtol_wing'),
    anomaly_kinds=('encroachment', 'illegal_construction', 'road_damage', 'blocked_drain', 'waterlogging'), max_alt_m=120.0,
    extra={
        'perception': {
            'road_damage': ('ROAD_DAMAGE', 'VISION', False),
            'blocked_drain': ('BLOCKED_DRAIN', 'VISION', False),
            'waterlogging': ('WATERLOGGING', 'VISION', False),
        },
        'ai_slot': 'government_ai',
        'actions': ('Municipal-zone split', 'Road / flood scan', 'Battery relay'),
        'detection_classes': ('flood', 'road_damage', 'encroachment', 'obstruction'),
    },
    notes='Custom AI slot government_ai (change-detection vs. the last survey).'))

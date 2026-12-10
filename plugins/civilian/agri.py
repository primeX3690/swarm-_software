"""Precision agriculture — crop scouting / mapping: area split lawnmower coverage, anomaly = pest / dry / waterlogged patch."""
from plugins import PluginSpec, register
from ops.spray import make_spray_mission as spray_mission      # spraying: spray_mission(field_polygon, n_drones, tank_l, rate_l_ha)

SECTOR = 'agri'


def mission(rect=(-100, -60, 100, 60), n_drones=6, swath=15.0, **_):
    return {'kind': 'area_coverage', 'rect': list(rect), 'n_strips': n_drones, 'swath': swath, 'usecase': 'agri'}


register(PluginSpec(
    sector=SECTOR, id='civil.agri', group='civilian', title='Precision agriculture scouting',
    summary='One-click field split: drones divide the field into strips, cover it with multispectral swath, flag stress patches.',
    mission=mission, workflow='agriculture.Agriculture', requires=('camera_ms',), optional=('rtk', 'thermal'), frames=('small_quad', 'vtol_wing'),
    anomaly_kinds=('pest', 'dry_patch', 'waterlogging', 'crop_disease'), max_alt_m=120.0,
    extra={
        'perception': {
            'pest': ('CROP_PEST', 'VISION', False),
            'crop_disease': ('CROP_DISEASE', 'NDVI', False),
            'dry_patch': ('CROP_STRESS', 'NDVI', False),
            'waterlogging': ('WATERLOGGING', 'NDVI', False),
        },
        'ai_slot': 'agri_ai',
        'actions': ('Voronoi field split', 'Crop / stress scan', 'Battery relay'),
        'detection_classes': ('crop', 'pest', 'dry_patch', 'waterlogging'),
    },
    notes='Swath width = camera footprint at altitude; endurance.swarm_capability() tells how many drones finish a farm in a given time.'))

"""BUILDING INSPECTION (real-estate / construction): facade + roof orbit passes at several heights, crack / seepage / roof-damage flags."""
from plugins import PluginSpec, register

SECTOR = 'building_inspection'


def mission(footprint=((-30, -20), (30, -20), (30, 20), (-30, 20), (-30, -20)), n_drones=4, passes=3, **_):
    return {'kind': 'corridor', 'polyline': [list(p) for p in footprint], 'n_strips': n_drones, 'passes': passes, 'usecase': 'building_inspection'}


register(PluginSpec(
    sector=SECTOR, id='civil.building_inspection', group='civilian', title='Building facade & roof inspection',
    summary='Drones split the building footprint loop; each pass is one inspection level; every defect is photo-hashed, geo-tagged and relayed.',
    mission=mission, workflow='terrain_mapping.TerrainMapping', requires=('camera_rgb',), optional=('thermal', 'lidar', 'rtk'), frames=('small_quad', 'medium_hex'),
    anomaly_kinds=('crack', 'water_seepage', 'roof_damage', 'facade_spalling', 'solar_panel_fault'), max_alt_m=120.0,
    extra={
        'perception': {
            'crack': ('STRUCTURAL_CRACK', 'VISION', True),
            'water_seepage': ('WATER_SEEPAGE', 'VISION', False),
            'roof_damage': ('ROOF_DAMAGE', 'VISION', False),
            'facade_spalling': ('FACADE_SPALLING', 'VISION', True),
            'solar_panel_fault': ('SOLAR_PANEL_HOTSPOT', 'THERMAL', False),
        },
        'ai_slot': 'building_inspection_ai',
        'actions': ('Facade-zone split', 'Multi-angle facade scan', 'Battery relay'),
        'detection_classes': ('crack', 'facade_damage', 'roof_damage'),
    },
    notes='Near-structure flight: use RTK/VIO (GNSS multipath at facades). Custom AI slot building_inspection_ai (crack/seepage segmentation).'))

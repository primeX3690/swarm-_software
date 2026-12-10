"""RAILWAY sector: autonomous track patrol — obstruction on track, rail/fastener defects, trespassers, vegetation, signal-cabinet checks."""
from plugins import PluginSpec, register

SECTOR = 'railway'


def mission(polyline=((-150, 0), (0, 40), (150, 0)), n_drones=6, passes=2, **_):
    return {'kind': 'corridor', 'polyline': [list(p) for p in polyline], 'n_strips': n_drones, 'passes': passes, 'usecase': 'railway'}


register(PluginSpec(
    sector=SECTOR, id='civil.railway', group='civilian', title='Railway autonomous track patrol',
    summary='Track centre-line split by chainage across drones; out-and-back patrol; obstruction/trespass alerts carry photo + chainage to the control room.',
    mission=mission, workflow='linear_inspection.LinearInspection', requires=('camera_rgb', 'thermal'), optional=('lidar', 'rtk'), frames=('vtol_wing', 'medium_hex'),
    anomaly_kinds=('track_obstruction', 'trespasser', 'rail_defect', 'vegetation_encroachment', 'hot_axle', 'cabinet_open'), max_alt_m=120.0,
    extra={
        'perception': {
            'rail_defect': ('TRACK_CRACK', 'VISION', True),
            'track_obstruction': ('TRACK_OBSTRUCTION', 'VISION', True),
            'hot_axle': ('HOT_AXLE', 'THERMAL', True),
            'vegetation_encroachment': ('VEGETATION_ENCROACHMENT', 'VISION', False),
            'cabinet_open': ('CABINET_OPEN', 'VISION', False),
        },
        'ai_slot': 'railway_ai',
        'actions': ('Track-zone split', 'Rail / fastener inspection', 'Battery relay'),
        'detection_classes': ('track_obstruction', 'crack', 'fastener', 'vegetation'),
    },
    notes='Fixed-wing VTOL for long corridors. Custom AI slot railway_ai (rail-defect / obstruction classifier). Tunnels = GNSS-denied -> VIO + trackside UWB anchors.'))

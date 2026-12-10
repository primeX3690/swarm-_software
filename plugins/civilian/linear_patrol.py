"""UTILITIES sector: autonomous patrol of power lines / pipelines / canals (railway has its own sector plugin: railway.py)."""
from plugins import PluginSpec, register

SECTOR = 'utilities'


def mission(polyline=((-150, 0), (0, 40), (150, 0)), n_drones=6, passes=2, **_):
    return {'kind': 'corridor', 'polyline': [list(p) for p in polyline], 'n_strips': n_drones, 'passes': passes, 'usecase': 'linear_patrol'}


register(PluginSpec(
    sector=SECTOR, id='civil.linear_patrol', group='civilian', title='Power-line / pipeline patrol (utilities)',
    summary='Asset line is split by arc-length across drones; each patrols its segment out-and-back; relief drones rotate in on low battery.',
    mission=mission, workflow='linear_inspection.LinearInspection', requires=('camera_rgb',), optional=('thermal', 'lidar'), frames=('vtol_wing', 'medium_hex'),
    anomaly_kinds=('intruder', 'hot_spot', 'vegetation_encroachment', 'conductor_damage', 'pipeline_leak', 'gas_leak'), max_alt_m=120.0,
    extra={
        'perception': {
            'hot_spot': ('THERMAL_HOTSPOT', 'THERMAL', True),
            'pipeline_leak': ('POSSIBLE_GAS_LEAK', 'THERMAL', True),
            'gas_leak': ('POSSIBLE_GAS_LEAK', 'THERMAL', True),
            'vegetation_encroachment': ('VEGETATION_ENCROACHMENT', 'VISION', False),
            'conductor_damage': ('CONDUCTOR_DAMAGE', 'VISION', True),
        },
        'ai_slot': 'utilities_ai',
        'actions': ('Line-corridor split', 'Insulator / crack scan', 'Battery relay'),
        'detection_classes': ('insulator', 'crack', 'corrosion', 'vegetation'),
    },
    notes='Fixed-wing VTOL is the efficient airframe for long corridors (endurance.performance); multirotors for detailed tower inspection.'))

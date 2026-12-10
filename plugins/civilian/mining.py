"""
Mining: pit survey (LiDAR volumetrics), stockpile measurement, gas/dust & slope-stability monitoring.
Fleet rule (brief point G): a mining customer receives ONLY drones that carry mining payloads (lidar + gas) + the mining
plugin; custom customer AI plugs in through custom_ai.py (slot 'mining_ai')."""
from plugins import PluginSpec, register

SECTOR = 'mining'


def mission(rect=(-100, -60, 100, 60), n_drones=6, swath=12.0, **_):
    return {'kind': 'area_coverage', 'rect': list(rect), 'n_strips': n_drones, 'swath': swath, 'usecase': 'mining'}


register(PluginSpec(
    sector=SECTOR, id='civil.mining', group='civilian', title='Mining survey & safety monitoring',
    summary='Pit/stockpile LiDAR survey, methane/dust sensing, slope-movement flags. Customer-trained AI loads as a signed model package.',
    mission=mission, workflow='terrain_mapping.TerrainMapping', requires=('lidar', 'gas_sensor'), optional=('thermal', 'rtk'), frames=('medium_hex', 'heavy_lift'),
    anomaly_kinds=('gas_leak', 'slope_instability', 'stockpile_deviation', 'equipment_fault', 'structural_crack'), max_alt_m=120.0,
    extra={
        'perception': {
            'gas_leak': ('POSSIBLE_GAS_LEAK', 'THERMAL', True),
            'structural_crack': ('STRUCTURAL_CRACK', 'VISION', True),
            'slope_instability': ('SLOPE_INSTABILITY', 'VISION', True),
            'stockpile_deviation': ('STOCKPILE_DEVIATION', 'VISION', False),
            'equipment_fault': ('EQUIPMENT_FAULT', 'VISION', False),
        },
        'ai_slot': 'mining_ai',
        'actions': ('Survey-zone split', 'Slope / stockpile scan', 'Battery relay'),
        'detection_classes': ('slope_change', 'stockpile', 'gas_leak', 'vehicle'),
    },
    notes='GNSS is poor in deep open-pit => run nav_modes DENIED/VIO + UWB anchors at pit rim; plan for dust on optics.'))

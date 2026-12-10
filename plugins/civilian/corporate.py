"""CORPORATE sector: campus / warehouse / yard audit — asset presence, safety violations, rooftop & solar checks."""
from plugins import PluginSpec, register

SECTOR = 'corporate'


def mission(rect=(-80, -50, 80, 50), n_drones=4, swath=10.0, **_):
    return {'kind': 'area_coverage', 'rect': list(rect), 'n_strips': n_drones, 'swath': swath, 'usecase': 'corporate'}


register(PluginSpec(
    sector=SECTOR, id='civil.corporate', group='civilian', title='Corporate campus / warehouse audit',
    summary='Scheduled coverage of yards and rooftops: asset audit, safety-rule violations, solar/HVAC faults, with a daily report from the ledger.',
    mission=mission, requires=('camera_rgb',), optional=('thermal', 'rfid_reader'), frames=('small_quad',),
    anomaly_kinds=('asset_missing', 'safety_violation', 'solar_panel_fault', 'blocked_exit'), max_alt_m=60.0,
    extra={
        'perception': {
            'asset_missing': ('ASSET_MISSING', 'VISION', False),
            'solar_panel_fault': ('SOLAR_PANEL_HOTSPOT', 'THERMAL', False),
            'blocked_exit': ('BLOCKED_EXIT', 'VISION', True),
        },
        'ai_slot': 'corporate_ai',
        'actions': ('Campus-zone split', 'Asset / rooftop scan', 'Battery relay'),
        'detection_classes': ('asset', 'person', 'roof_damage', 'vehicle'),
    },
    notes='Custom AI slot corporate_ai (PPE / asset detector trained on the customer site).'))

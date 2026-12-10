"""
Threat TRACK & CONTAIN (non-kinetic): on corroborated threat (k independent reports) the 2 best-scored drones (battery+distance bid)
hold a standoff ring and keep the target tracked/contained in sensor view while the rest continue surveillance.
No terminal-engagement / ramming / weapon logic exists in SwarmOS — standoff is enforced (never inside 0.8 x standoff)."""
from plugins import PluginSpec, register

SECTOR = 'surveillance'


def configure(engine):
    engine.responder_slots = 2


def mission(rect=(-100, -60, 100, 60), n_drones=8, swath=20.0, **_):
    return {'kind': 'area_coverage', 'rect': list(rect), 'n_strips': n_drones, 'swath': swath, 'usecase': 'surveillance_track'}


def start_wall_replay(scenario):
    from .airspace_monitor import activate

    return activate(scenario)


register(PluginSpec(
    sector=SECTOR, id='def.contain_track', group='defence', title='Threat track & contain (non-kinetic)',
    summary='Decentralized bidding picks 2 shadow drones; coverage tasks of diverted drones are re-auctioned; DAG logs THREAT_CONFIRMED.',
    mission=mission, configure=configure, requires=('camera_eo', 'thermal'), optional=('rf_sensor',), frames=('small_quad',),
    anomaly_kinds=('hostile_uav', 'vehicle', 'personnel'), max_alt_m=350.0,
    extra={
        'ai_slot': 'surveillance_ai',
        'actions': ('Survey-zone split', 'Cooperative situation scan', 'Battery relay'),
        'detection_classes': ('hostile_uav', 'vehicle', 'personnel'),
        'simulation_test': ('C-UAS Containment Wall', start_wall_replay),
    }))

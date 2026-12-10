import os
import subprocess
import sys
from types import SimpleNamespace

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
ROOT = os.path.abspath(ROOT)
sys.path.insert(0, ROOT)
try:
    import ursina  # noqa: F401
except ImportError:
    sys.path.insert(0, os.path.join(ROOT, 'tests', 'ursina_stub'))

from ops import keymap
from ops.headless import make_swarm
from ops.ursina_bridge import OpsOverlay


def test_context_keys_are_unique_and_legacy_binding_return_shape_is_stable():
    bindings = keymap.validate_keymap()
    assert len(bindings) == len(keymap.LEGACY_BINDINGS) + len(keymap.NEW_BINDINGS)
    assert dict(keymap.CONTEXT_BINDINGS) == {
        'x': 'Previous sector',
        'z': 'Next sector',
        'a': 'Sector action 1',
        'n': 'Sector action 2',
        'w': 'Sector action 3',
    }


def test_sector_cycle_updates_dynamic_hud_and_actions_execute():
    _, drones = make_swarm(4, seed=19)
    legend = SimpleNamespace(text='')
    overlay = OpsOverlay(drones, lambda _message: None, lambda _event: None,
                         key_legend_label=legend)
    initial = overlay.current_plugin()
    assert 'X/Z Previous/Next sector' in legend.text
    assert 'Action A:' in legend.text and 'N:' in legend.text and 'W:' in legend.text
    assert overlay.key('z') and overlay.current_plugin() != initial
    assert overlay.key('a') and overlay._last_sector_result is not None
    assert overlay.key('n') and overlay.key('w')


def test_civilian_build_mode_never_imports_defence_missions():
    env = dict(os.environ, SWARMOS_BUILD_MODE='CIVILIAN')
    env['PYTHONPATH'] = os.pathsep.join((os.path.join(ROOT, 'tests', 'ursina_stub'), ROOT))
    code = (
        "import sys, plugins; plugins.discover(); "
        "assert f\"plugins.{'defence'}.missions\" not in sys.modules; "
        "assert not any(k.startswith('def.') for k in plugins.discover())"
    )
    result = subprocess.run([sys.executable, '-c', code], cwd=ROOT, env=env,
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr


def test_sector_formations_are_selected_without_disarming_world_scenarios():
    from ops.mission_lifecycle import FIELD, LINEAR, MAPPING, RECON, SEARCH, formations_for

    expected = {'agri': FIELD, 'railway': LINEAR, 'utilities': LINEAR, 'rescue': SEARCH, 'mining': MAPPING}
    for name, options in expected.items():
        assert formations_for(SimpleNamespace(group='civilian', sector=name)) == options
    assert formations_for(SimpleNamespace(group='defence', sector='surveillance')) == RECON

    _, drones = make_swarm(4, seed=19)
    overlay = OpsOverlay(drones, lambda message: None, lambda event: None)
    assert overlay.select_formation(1)
    chosen = overlay.selected_formation()
    assert overlay.key('z')
    assert overlay.key('x')
    assert overlay.selected_formation() == chosen
    assert overlay.start_autonomous(offline=True)
    assert overlay.lifecycle.formation == chosen and overlay.lifecycle.phase == 'Takeoff'
    assert not overlay.engine.ground_link_available
    assert all(agent.mission['id'] == overlay.engine.mission_id for agent in overlay.engine.agents.values())

    assert overlay.key('f3')
    assert overlay.engine.threats


def test_hybrid_preference_coexists_with_jammer_fallback():
    from ops.hybrid_navigation import HybridNavigation
    from spectrum import SpectrumEnvironment

    engine, drones = make_swarm(2, seed=19)
    hybrid = HybridNavigation()
    spectrum = SpectrumEnvironment()
    hybrid.manual_offline = True
    spectrum.jammer_active = True
    hybrid.refresh(drones, engine, spectrum, None)
    assert hybrid.offline and not engine.ground_link_available
    hybrid.manual_offline = False
    hybrid.refresh(drones, engine, spectrum, None)
    assert hybrid.offline and all(drone.hybrid_gnss_denied for drone in drones)
    spectrum.jammer_active = False
    hybrid.refresh(drones, engine, spectrum, SimpleNamespace(key='v'))
    assert hybrid.offline
    hybrid.refresh(drones, engine, spectrum, None)
    assert hybrid.label(engine) == 'GPS + Cloud' and engine.ground_link_available


def test_profile_switch_preserves_flight_and_cleans_up_a_completed_sortie():
    from ops.scenario_controller import ScenarioController
    from ops.ursina_bridge import OpsOverlay

    _, drones = make_swarm(2, seed=19)
    overlay = OpsOverlay(drones, lambda _message: None, lambda _event: None,
                         preferred_profile='CIVILIAN')
    if not overlay.can_switch_profile:
        return

    scenarios = ScenarioController()
    cleanup = []

    def activate(scenario):
        scenario.cleanup.callback(cleanup.append, overlay.profile_name)
        return True

    assert overlay.select_formation(1)
    original_sector = overlay.current_plugin()
    assert overlay.start_autonomous(offline=False)
    engine = overlay.engine
    ids = {d.id: (d.dag, d.target_flight_height) for d in drones}
    drones[0].state = 'flying'
    scenarios.toggle('o', 'Moving Obstacle', activate)
    assert not overlay.switch_profile(scenarios.clear)
    assert not cleanup and drones[0].state == 'flying'

    for d in drones:
        d.state = 'landed'
    assert overlay.switch_profile(scenarios.clear)
    assert overlay.profile_name == 'Defense' and cleanup == ['Civilian']
    assert overlay.lifecycle.phase == 'Ready' and engine.mission_id is None
    assert overlay.engine is engine and all(a.mission is None for a in engine.agents.values())
    assert {d.id: (d.dag, d.target_flight_height) for d in drones} == ids
    assert all(overlay._plugin_specs[pid].group == 'defence' for pid in overlay.use_cases)

    assert overlay.switch_profile(scenarios.clear)
    assert overlay.profile_name == 'Civilian'
    assert overlay.current_plugin() == original_sector
    assert overlay.selected_formation() == overlay.formation_options()[1]


def test_start_during_operator_return_keeps_the_existing_mission():
    _, drones = make_swarm(2, seed=19)
    overlay = OpsOverlay(drones, lambda _message: None, lambda _event: None)
    assert overlay.start_autonomous(offline=False)
    mission_id = overlay.engine.mission_id
    drones[0].state = 'landing'
    drones[1].state = 'landed'
    overlay.stop_for_operator_return()
    assert not overlay.start_autonomous(offline=False)
    assert overlay.engine.mission_id == mission_id
    assert drones[0].state == 'landing'


def test_takeoff_does_not_snap_down_when_starting_above_target():
    from drone import Drone
    from ursina import Vec3

    drone = SimpleNamespace(id=1, y=4.0, target_flight_height=3.0,
                            state='takeoff', velocity=Vec3(0, 0, 0), label=SimpleNamespace(text=''))
    Drone.move(drone, 0.05)
    assert drone.state == 'flying'
    assert drone.y == 4.0

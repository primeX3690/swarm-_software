"""Check sector-flight integration and the primary simulation modules."""
import os, sys, types
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, ROOT)
try:
    import ursina  # noqa: F401
except ImportError:
    sys.path.insert(0, os.path.join(ROOT, 'tests', 'ursina_stub'))


def test_main_source_uses_primary_modules_and_keeps_transit_separation():
    src = open(os.path.join(ROOT, 'main.py'), encoding='utf-8').read()
    assert 'transit = ops.pre(' in src and 'boids.safety_pass(d, drones)' in src
    assert 'from formation import' not in src and 'import mesh_comms' not in src and 'px4_drone' not in src.replace('px4_drone.py does not exist', '')
    assert 'from flight_wiring import PX4Shadow' in src and 'from network_emulation import NetworkEmulator' in src


def test_main_launches_on_start_and_px4_bridge_shadow_tracks_truth():
    from ursina import time as utime
    src = open(os.path.join(ROOT, 'main.py'), encoding='utf-8').read().replace('\napp.run()', '\n')
    m = types.ModuleType('main_wired'); m.__dict__['__file__'] = os.path.join(ROOT, 'main.py')
    cwd = os.getcwd(); os.chdir(ROOT)
    try:
        exec(compile(src, 'main.py', 'exec'), m.__dict__)
        for _ in range(60):
            utime.dt = 0.05; m.update()
        assert all(d.state == 'grounded' for d in m.drones)
        m.input('f1')
        assert m.ops.lifecycle.phase == 'Takeoff'
        for _ in range(250):
            utime.dt = 0.05; m.update()
        assert any(d.state == 'flying' for d in m.drones)
        assert m.current_mode == 'A'
        m.input('m'); assert m.current_mode == 'B'; m.input('m'); assert m.current_mode == 'A'      # Mode A/B toggle untouched
        for _ in range(100):
            utime.dt = 0.05; m.update()
        assert m.px4_shadow.err < 3.0, m.px4_shadow.err       # bridge belief (measured inputs only) stays near truth
        assert 'PX4 bridge' in m.nav_label.text
    finally:
        os.chdir(cwd)


def test_benchmark_imports_without_missing_formation_or_mesh_files():
    import importlib
    b = importlib.import_module('benchmark')
    assert b.get_formation_offsets.__module__ == 'boids'
    assert b.sync_dags.__module__ == 'network_emulation'
    r = b.run_dag_forged_event_test(True, seed=1)
    assert r['honest_nodes_holding_forged_event'] == 0
    r = b.run_dag_forged_event_test(False, seed=1)
    assert r['honest_nodes_holding_forged_event'] > 0


def test_profile_separation_in_every_build_flavour():
    import profiles, plugins
    mode = profiles.baked_mode()
    if mode == 'CIVILIAN':
        found = plugins.discover()
        assert found and all(s.group == 'civilian' for s in found.values())
        assert not os.path.exists(os.path.join(ROOT, 'plugins', 'defence'))
    elif mode == 'DEFENCE':
        found = plugins.discover()
        assert found and all(s.group == 'defence' for s in found.values())
        assert not os.path.exists(os.path.join(ROOT, 'plugins', 'civilian'))
        assert plugins.discover('CIVILIAN') == {}
    else:                                                   # dev tree
        civ = plugins.discover('CIVILIAN')
        assert civ and not any(k.startswith('def.') for k in civ)

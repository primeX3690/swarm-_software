import json
import os
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, ROOT)

import build_packager


def _plugin_files(package, group):
    folder = os.path.join(package, 'drone_node', 'plugins', group)
    return sorted(name for name in os.listdir(folder) if name.endswith('.py'))


def _assert_package_loads(package, expected_plugin, expected_mode):
    drone_root = os.path.join(package, 'drone_node')
    result = subprocess.run(
        [sys.executable, '-c', "import plugins,profiles; print(profiles.build_mode(), sorted(plugins.discover()))"],
        cwd=drone_root,
        env=dict(os.environ, PYTHONPATH=drone_root),
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == f"{expected_mode} ['{expected_plugin}']"


def test_civilian_mining_package_contains_only_its_plugin_and_slot(tmp_path):
    package = build_packager.build_package('CIVILIAN', 'MINING', tmp_path)
    assert _plugin_files(package, 'civilian') == ['__init__.py', 'mining.py']
    workflows = package / 'drone_node' / 'plugins' / 'civilian' / '_workflows'
    assert {file.name for file in workflows.glob('*.py')} == {'__init__.py', 'common.py', 'terrain_mapping.py'}
    assert not os.path.exists(os.path.join(package, 'drone_node', 'plugins', 'defence'))
    assert os.path.isfile(os.path.join(package, 'drone_node', 'plugins', 'civilian', 'models', 'mining', 'slot.json'))
    assert not os.path.exists(os.path.join(package, 'drone_node', 'plugins', 'civilian', 'models', 'agri'))
    assert not os.path.exists(os.path.join(package, 'drone_node', 'plugins', 'civilian', 'railway.py'))
    assert not os.path.exists(os.path.join(package, 'drone_node', 'plugins', 'civilian', 'models', 'railway'))
    with open(os.path.join(package, 'drone_node', 'manifest.json'), encoding='utf-8') as stream:
        manifest = json.load(stream)
    assert manifest['plugin_id'] == 'civil.mining' and manifest['ai_slot'] == 'mining_ai'
    assert len(manifest['actions']) == 3
    assert os.path.isfile(os.path.join(package, 'gcs_client', 'gcs_dashboard', 'app.py'))
    assert os.path.isfile(os.path.join(package, 'gcs_client', 'manifest.json'))
    _assert_package_loads(package, 'civil.mining', 'CIVILIAN')


def test_defence_isr_package_contains_only_recon_and_never_civilian(tmp_path):
    package = build_packager.build_package('DEFENCE', 'ISR', tmp_path)
    assert _plugin_files(package, 'defence') == ['__init__.py', 'recon.py']
    assert not os.path.exists(os.path.join(package, 'drone_node', 'plugins', 'civilian'))
    with open(os.path.join(package, 'gcs_client', 'manifest.json'), encoding='utf-8') as stream:
        manifest = json.load(stream)
    assert manifest['requested_sector'] == 'ISR'
    assert manifest['plugin_id'] == 'def.recon' and manifest['ai_slot'] == 'surveillance_ai'
    _assert_package_loads(package, 'def.recon', 'DEFENCE')
    drone_root = os.path.join(package, 'drone_node')
    code = (
        "import sys; import plugins; "
        "from types import SimpleNamespace; "
        "from hw.vision import Detection; "
        "from ops.sector_algorithms import action_labels, execute_action; "
        "from vision.edge_detector import EdgeDetector; "
        "spec=plugins.get('def.recon'); "
        "assert len(action_labels(spec.group, spec.sector, spec.id)) == 3; "
        "found=EdgeDetector(sector=spec.sector, plugin_id=spec.id).detect("
        "simulated=(Detection('vehicle', .9, (0, 0, 1, 1)),)); "
        "assert [item.label for item in found] == ['vehicle']; "
        "node=SimpleNamespace(id='D1', position=SimpleNamespace(x=0, z=0), "
        "state='flying', battery=100); "
        "assert execute_action(spec.group, spec.sector, 1, [node], "
        "(-10, -10, 10, 10), spec.id); "
        "assert 'plugins.defence.missions' not in sys.modules"
    )
    result = subprocess.run(
        [sys.executable, '-c', code],
        cwd=drone_root,
        env=dict(os.environ, PYTHONPATH=drone_root),
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stderr


def test_defence_high_risk_package_uses_registered_missions_module(tmp_path):
    package = build_packager.build_package('DEFENCE', 'HIGH_RISK_PERIMETER', tmp_path)
    assert _plugin_files(package, 'defence') == ['__init__.py', 'missions.py']
    with open(os.path.join(package, 'drone_node', 'manifest.json'), encoding='utf-8') as stream:
        manifest = json.load(stream)
    assert manifest['plugin_id'] == 'def.high_risk_perimeter'
    assert manifest['model_path'] == 'plugins/defence/models/missions/best.pt'
    assert os.path.isfile(os.path.join(
        package, 'drone_node', 'plugins', 'defence', 'models', 'missions', 'slot.json'
    ))
    _assert_package_loads(package, 'def.high_risk_perimeter', 'DEFENCE')


def test_packager_rejects_unknown_sector_and_existing_output(tmp_path):
    try:
        build_packager.build_package('CIVILIAN', 'NOT_A_SECTOR', tmp_path)
    except ValueError as error:
        assert 'unknown CIVILIAN sector' in str(error)
    else:
        raise AssertionError('unknown sector was accepted')
    package = build_packager.build_package('CIVILIAN', 'MINING', tmp_path)
    try:
        build_packager.build_package('CIVILIAN', 'MINING', tmp_path)
    except FileExistsError:
        pass
    else:
        raise AssertionError('existing package was overwritten')

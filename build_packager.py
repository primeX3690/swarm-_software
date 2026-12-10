"""Build a physically sector-scoped drone node and standalone GCS client."""

import argparse
import ast
import hashlib
import json
import os
import re
import shutil
import tempfile
from contextlib import contextmanager
from pathlib import Path


ROOT = Path(__file__).resolve().parent
SECTOR_MODULES = {
    'CIVILIAN': {
        'AGRI': 'agri',
        'MINING': 'mining',
        'SAR': 'sar',
        'RESCUE': 'sar',
        'RAILWAY': 'railway',
        'SECURITY': 'perimeter',
        'PERIMETER': 'perimeter',
        'UTILITIES': 'linear_patrol',
        'LINEAR_PATROL': 'linear_patrol',
        'BUILDING_INSPECTION': 'building_inspection',
        'DELIVERY': 'delivery',
        'CORPORATE': 'corporate',
        'GOVERNMENT': 'government',
    },
    'DEFENCE': {
        'ISR': 'recon',
        'SURVEILLANCE': 'recon',
        'RECON': 'recon',
        'CONVOY_SECURITY': 'overwatch',
        'OVERWATCH': 'overwatch',
        'CONTAIN_TRACK': 'contain_track',
        'HIGH_RISK_PERIMETER': 'missions',
    },
}
_SKIP_DIRS = {'__pycache__', '.git', '.pytest_cache', 'venv', 'dist'}
_SKIP_CPP = {'nav_node', 'nav_node.exe', 'nav_node_civilian', 'nav_node_civilian.exe',
             'nav_node_defence', 'nav_node_defence.exe'}
_INTERNAL_TOP_LEVEL = {'core', 'ops', 'vision', 'plugins', 'gcs_dashboard'}


@contextmanager
def _profile_environment(mode):
    import profiles

    if profiles.is_locked() and profiles.build_mode() != mode:
        raise ValueError(f"source tree is locked to {profiles.build_mode()}, not {mode}")
    old_mode = os.environ.get('SWARMOS_BUILD_MODE')
    old_sectors = os.environ.pop('SWARMOS_SECTORS', None)
    os.environ['SWARMOS_BUILD_MODE'] = mode
    try:
        yield
    finally:
        if old_mode is None:
            os.environ.pop('SWARMOS_BUILD_MODE', None)
        else:
            os.environ['SWARMOS_BUILD_MODE'] = old_mode
        if old_sectors is not None:
            os.environ['SWARMOS_SECTORS'] = old_sectors


def _plugin_spec(mode, module):
    import plugins

    with _profile_environment(mode):
        found = plugins.discover()
    matches = [
        spec for spec in found.values()
        if spec.mission.__module__.rsplit('.', 1)[-1] == module
    ]
    if len(matches) != 1:
        raise ValueError(f'plugin module {module!r} is not uniquely available in {mode} mode')
    return matches[0]


def _copytree(source, destination):
    def ignore(directory, names):
        ignored = {name for name in names if name in _SKIP_DIRS or name.endswith(('.pyc', '.pyo'))}
        if os.path.basename(directory) == 'cpp':
            ignored.update(name for name in names if name in _SKIP_CPP)
        return ignored

    shutil.copytree(source, destination, ignore=ignore)


def _local_modules(path):
    try:
        tree = ast.parse(path.read_text(encoding='utf-8'), filename=str(path))
    except (SyntaxError, UnicodeDecodeError):
        return set()
    modules = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            modules.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            modules.add(node.module)
            package_path = ROOT.joinpath(*node.module.split('.'))
            if package_path.is_dir():
                modules.update(f'{node.module}.{alias.name}' for alias in node.names
                               if (package_path / f'{alias.name}.py').is_file())
    return modules


def _collect_support_sources(start_files):
    queue, visited, selected = list(start_files), set(), set()
    while queue:
        source = Path(queue.pop()).resolve()
        if source in visited or not source.is_file():
            continue
        visited.add(source)
        for module in _local_modules(source):
            top = module.split('.', 1)[0]
            if top in _INTERNAL_TOP_LEVEL or top == 'profiles':
                continue
            candidate = ROOT.joinpath(*module.split('.')).with_suffix('.py')
            if candidate.is_file():
                if candidate not in selected:
                    selected.add(candidate)
                    queue.append(candidate)
                continue
            package_dir = ROOT.joinpath(*module.split('.'))
            init_file = package_dir / '__init__.py'
            if init_file.is_file() and package_dir != ROOT:
                if init_file not in selected:
                    selected.add(init_file)
                    queue.append(init_file)
    return selected


def _copy_support_files(drone_root, start_files):
    support = _collect_support_sources(start_files)
    support.add(ROOT / 'profiles.py')
    support.add(ROOT / 'config.py')
    for source in sorted(support):
        relative = source.relative_to(ROOT)
        target = drone_root / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, target)


def _write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, sort_keys=True) + '\n', encoding='utf-8')


def build_package(mode, sector, out_dir='dist', package_name=None):
    mode = str(mode).strip().upper()
    if mode not in SECTOR_MODULES:
        raise ValueError('mode must be CIVILIAN or DEFENCE')
    requested_sector = str(sector).strip().upper().replace('-', '_').replace(' ', '_')
    module = SECTOR_MODULES[mode].get(requested_sector)
    if module is None:
        raise ValueError(f"unknown {mode} sector {sector!r}; choose from {sorted(SECTOR_MODULES[mode])}")
    spec = _plugin_spec(mode, module)
    package_name = package_name or f"swarmos-{mode.lower()}-{requested_sector.lower()}"
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]*', package_name):
        raise ValueError('package_name may contain only letters, numbers, dot, underscore and hyphen')

    from ops.sector_algorithms import action_labels

    with _profile_environment(mode):
        actions = list(action_labels(spec.group, spec.sector, spec.id))
    if len(actions) != 3:
        raise ValueError(f'plugin {spec.id} must define exactly three context actions')
    model_relative = Path('plugins') / spec.group / 'models' / module / 'best.pt'
    model_source = ROOT / model_relative
    package_manifest = {
        'schema_version': 1,
        'package_name': package_name,
        'mode': mode,
        'sector': spec.sector,
        'requested_sector': requested_sector,
        'plugin_id': spec.id,
        'ai_slot': spec.ai_slot,
        'model_path': model_relative.as_posix(),
        'model_available': model_source.is_file() and model_source.stat().st_size > 0,
        'actions': actions,
    }

    output = Path(out_dir).resolve()
    output.mkdir(parents=True, exist_ok=True)
    destination = output / package_name
    if destination.exists():
        raise FileExistsError(f'package already exists: {destination}')
    stage = Path(tempfile.mkdtemp(prefix=f'.{package_name}-', dir=str(output)))
    try:
        drone_root = stage / 'drone_node'
        gcs_root = stage / 'gcs_client'
        for directory in ('core', 'cpp', 'vision', 'ops'):
            _copytree(ROOT / directory, drone_root / directory)

        group = spec.group
        plugin_module = spec.mission.__module__.rsplit('.', 1)[-1]
        plugin_root = drone_root / 'plugins'
        plugin_group_root = plugin_root / group
        plugin_group_root.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / 'plugins' / '__init__.py', plugin_root / '__init__.py')
        shutil.copy2(ROOT / 'plugins' / group / '__init__.py', plugin_group_root / '__init__.py')
        plugin_source = ROOT / 'plugins' / group / f'{plugin_module}.py'
        shutil.copy2(plugin_source, plugin_group_root / plugin_source.name)
        if spec.workflow:
            source_dir = plugin_source.parent / '_workflows'
            target_dir = plugin_group_root / '_workflows'
            target_dir.mkdir()
            workflow_module = spec.workflow.split('.')[0]
            for name in ('__init__.py', 'common.py', f'{workflow_module}.py'):
                shutil.copy2(source_dir / name, target_dir / name)
        slot_source = ROOT / 'plugins' / group / 'models' / plugin_module
        slot_target = plugin_group_root / 'models' / plugin_module
        if slot_source.is_dir():
            _copytree(slot_source, slot_target)
        else:
            _write_json(slot_target / 'slot.json', {
                'ai_slot': spec.ai_slot, 'weights': 'best.pt', 'format': 'ultralytics-yolov8',
                'required': False,
            })
        if model_source.is_file():
            if model_source.is_symlink():
                raise ValueError('model weights must not be a symlink')
            slot_target.mkdir(parents=True, exist_ok=True)
            shutil.copy2(model_source, slot_target / 'best.pt')

        starts = [path for folder in ('core', 'ops', 'vision') for path in (ROOT / folder).rglob('*.py')]
        starts.append(plugin_source)
        _copy_support_files(drone_root, starts)
        build_id = hashlib.sha256(
            f'{mode}|{spec.sector}|{spec.id}|{spec.ai_slot}'.encode('utf-8')
        ).hexdigest()[:16]
        (drone_root / '_build_flags.py').write_text(
            f"BUILD_MODE = {mode!r}\nSECTORS = ({spec.sector!r},)\nBUILD_ID = {build_id!r}\n",
            encoding='utf-8',
        )
        _write_json(drone_root / 'manifest.json', package_manifest)

        _copytree(ROOT / 'gcs_dashboard', gcs_root / 'gcs_dashboard')
        shutil.copy2(ROOT / 'requirements-gcs.txt', gcs_root / 'requirements-gcs.txt')
        _write_json(gcs_root / 'manifest.json', package_manifest)
        (gcs_root / 'package-info.txt').write_text(
            f'{package_name}\nmode={mode}\nsector={spec.sector}\nplugin={spec.id}\n',
            encoding='utf-8',
        )
        os.replace(stage, destination)
    finally:
        if stage.exists():
            shutil.rmtree(stage)
    return destination


def main(argv=None):
    parser = argparse.ArgumentParser(description='Package one profile and sector with its standalone GCS dashboard.')
    parser.add_argument('--mode', required=True, choices=('CIVILIAN', 'DEFENCE'))
    parser.add_argument('--sector', required=True, help='e.g. MINING, RAILWAY, ISR or CONVOY_SECURITY')
    parser.add_argument('--out', default='dist', help='output directory (default: dist)')
    parser.add_argument('--package-name', help='package folder name (default: swarmos-<mode>-<sector>)')
    args = parser.parse_args(argv)
    result = build_package(args.mode, args.sector, args.out, args.package_name)
    print(f'Package created: {result}')
    print(f"GCS: python -m gcs_dashboard.app --manifest {result / 'gcs_client' / 'manifest.json'}")
    print(f"SITL: python -m gcs_dashboard.sitl --manifest {result / 'gcs_client' / 'manifest.json'} --seconds 60 --drones 8")


if __name__ == '__main__':
    main()

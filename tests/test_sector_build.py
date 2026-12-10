"""VENDOR-ONLY (not shipped): a sector build contains core + profile + that ONE sector, runs its own tests, refuses other sectors' AI."""
import os, subprocess, sys, tempfile
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, ROOT)
import build_variant


def _py(d, code):
    env = dict(os.environ); env.pop('SWARMOS_SECTORS', None)
    return subprocess.run([sys.executable, '-c', code], cwd=d, capture_output=True, text=True, env=env, timeout=600)


def test_railway_build_has_only_railway_and_cannot_load_other_sector():
    if not os.path.isdir(os.path.join(ROOT, 'plugins', 'civilian')):
        return
    with tempfile.TemporaryDirectory() as out:
        d, _ = build_variant.build('civilian', out, src=ROOT, sectors=['railway'])
        assert sorted(os.listdir(os.path.join(d, 'plugins', 'civilian'))) == ['__init__.py', 'railway.py'] or \
            sorted(f for f in os.listdir(os.path.join(d, 'plugins', 'civilian')) if f.endswith('.py')) == ['__init__.py', 'railway.py']
        assert not os.path.exists(os.path.join(d, 'plugins', 'defence'))
        r = _py(d, "import plugins; print(sorted(plugins.discover()))")
        assert r.stdout.strip() == "['civil.railway']", (r.stdout, r.stderr[-300:])
        r = _py(d, "import plugins.civilian.agri")
        assert r.returncode != 0 and 'ModuleNotFoundError' in r.stderr
        r = _py(d, "import plugins; plugins.get('civil.agri')")
        assert r.returncode != 0
        r = _py(d, "import os; os.environ['SWARMOS_SECTORS']='agri'; import profiles; print(profiles.allowed_sectors())")
        assert r.stdout.strip() == "('railway',)"                       # env override ignored in a locked build
        assert build_variant.verify(d) == []
        r = _py(d, "import sys; sys.path.insert(0,'tests'); import test_sector_runtime as t; t.test_installed_sectors_match_build_lock_and_each_runs(); print('OK')")
        assert r.stdout.strip().endswith('OK'), (r.stdout, r.stderr[-500:])


def test_defence_surveillance_build_excludes_civilian_and_other_defence_sector():
    if not os.path.isdir(os.path.join(ROOT, 'plugins', 'defence')):
        return
    with tempfile.TemporaryDirectory() as out:
        d, _ = build_variant.build('defence', out, src=ROOT, sectors=['surveillance'])
        files = sorted(f for f in os.listdir(os.path.join(d, 'plugins', 'defence')) if f.endswith('.py'))
        assert files == ['__init__.py', 'airspace_monitor.py', 'contain_track.py', 'recon.py'], files
        assert not os.path.exists(os.path.join(d, 'plugins', 'civilian'))
        assert not os.path.exists(os.path.join(d, 'plugins', 'defence', 'overwatch.py'))


def test_unknown_sector_is_rejected():
    with tempfile.TemporaryDirectory() as out:
        try:
            build_variant.build('civilian', out, src=ROOT, sectors=['nonexistent'])
        except SystemExit:
            return
        raise AssertionError('unknown sector accepted')

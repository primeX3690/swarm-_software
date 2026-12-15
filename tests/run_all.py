"""Dependency-free test runner:  python tests/run_all.py   (pytest bhi chalega)"""
import importlib, os, sys, time, traceback
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, '..'))
try:
    import ursina  # noqa: F401  (real engine wins)
except ImportError:   # headless CI / sandbox: use the tiny stand-in in tests/ursina_stub
    sys.path.insert(0, os.path.join(HERE, 'ursina_stub'))
def main(only=None):
    failed = 0
    for fn in sorted(os.listdir(HERE)):
        if not (fn.startswith('test_') and fn.endswith('.py')) or (only and only not in fn):
            continue
        mod = importlib.import_module(fn[:-3])
        for name in sorted(n for n in dir(mod) if n.startswith('test_')):
            t0 = time.time()
            try:
                getattr(mod, name)()
                print(f"PASS {fn[:-3]}::{name}  ({time.time()-t0:.1f}s)")
            except Exception:
                failed += 1
                print(f"FAIL {fn[:-3]}::{name}"); traceback.print_exc()
    print("\nALL TESTS PASSED" if not failed else f"\n{failed} FAILED")
    return failed
if __name__ == '__main__':
    try:
        import pytest            # several tests need pytest fixtures (tmp_path, monkeypatch)
    except ImportError:
        pass
    else:
        sys.exit(pytest.main([HERE, '-q'] + (['-k', sys.argv[1]] if len(sys.argv) > 1 else [])))
    sys.exit(1 if main(sys.argv[1] if len(sys.argv) > 1 else None) else 0)

"""REAL main.py loop with 100 drones (real Drone class: physics, altitude hold, Navigator, boids Mode A, staggered launch).
Measures the 3-D pairwise minimum separation of airborne drones. Gate: min >= 1.2 m and zero near-miss (< 1.0 m).
Run: python tests/smoke_separation100.py            (needs no window; real ursina not required)"""
import os, sys, types, time as _t
os.environ['SWARMOS_SWARM_SIZE'] = os.environ.get('SWARMOS_SWARM_SIZE', '100')
ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
sys.path.insert(0, ROOT); os.chdir(ROOT)
try:
    import ursina
except ImportError:
    sys.path.insert(0, os.path.join(ROOT, 'tests', 'ursina_stub')); import ursina
from ursina import time as utime


def run(sim_seconds=75.0, dt=0.05):
    src = open(ROOT + '/main.py', encoding='utf-8').read().replace('\napp.run()', '\n')
    main = types.ModuleType('main'); main.__dict__['__file__'] = ROOT + '/main.py'
    exec(compile(src, 'main.py', 'exec'), main.__dict__)
    n = len(main.drones)
    for d in main.drones:
        d.takeoff_enabled = True      # launch command (same flag F1 sets); without it every drone stays grounded
    peak = 0
    min_d, near, below = 1e9, set(), 0
    t0 = _t.time()
    for k in range(int(sim_seconds / dt)):
        utime.dt = dt
        main.update()
        air = [d for d in main.drones if d.state in ('takeoff', 'flying', 'rth', 'landing')]
        peak = max(peak, len(air))
        step_min = 1e9
        for i in range(len(air)):
            pi = air[i].position
            for j in range(i + 1, len(air)):
                pj = air[j].position
                if abs(pi.x - pj.x) > 3 or abs(pi.z - pj.z) > 3:
                    continue
                dd = (pi - pj).length()
                step_min = min(step_min, dd)
                if dd < 1.0:
                    near.add((air[i].id, air[j].id))
        min_d = min(min_d, step_min)
        below += step_min < 1.2
    return {'peak_airborne': peak, 'drones': n, 'sim_s': sim_seconds, 'wall_s': round(_t.time() - t0, 1), 'min_pairwise_m': round(min_d, 3),
            'near_miss_pairs_lt_1m': len(near), 'steps_below_1_2m': below, 'states': sorted({d.state for d in main.drones})}


if __name__ == '__main__':
    r = run()
    print(r)
    ok = r['peak_airborne'] == r['drones'] and r['min_pairwise_m'] >= 1.2 and r['near_miss_pairs_lt_1m'] == 0
    print('GATE (>=1.2 m, zero near-miss):', 'PASS' if ok else 'FAIL')
    sys.exit(0 if ok else 1)

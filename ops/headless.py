"""
ops/headless.py — physical, window-less drone + simulator loop for the Ops Engine.
Same duck-typed interface as Ursina `Drone`; used by tests, benchmarks (100-drone GPS dropout, 5-trigger demo) and
`python -m ops.headless`. Speeds / ranges are in real metres & seconds; battery uses endurance.py power model
(optionally `time_scale`-accelerated so a 10-minute demo can show battery rotation — stated in the report).
"""
import math
import random

from ursina import Vec3

import config
from dag_consensus import ConsensusDAGLedger
from endurance import CATALOG, BatteryDrain
from nav_modes import install
from navigation import nav_pos, update_swarm_navigation
from ops.engine import OpsEngine, OpsConfig


class OpsDrone:
    CLIMB = 3.0
    DESCENT = 2.0

    def __init__(self, i, x, z, height=30.0, frame='small_quad', grade='vio', reserve=False, time_scale=1.0,
                 cruise=8.0, wind=None, takeoff_window=2.0):
        self.id = i
        self.position = Vec3(x, 0.3, z)
        self.velocity = Vec3(0, 0, 0)
        self.target_flight_height = height + random.uniform(-0.5, 0.5)       # caller adds altitude layers (vertical deconfliction)
        self.home_position = Vec3(x, self.target_flight_height, z)
        self.estimated_position = Vec3(x, self.target_flight_height, z)
        self.battery = 100.0
        self.state = 'landed' if reserve else 'grounded'
        self.takeoff_delay = random.uniform(0, takeoff_window)
        self.dag = ConsensusDAGLedger(owner_id=i)
        self.mission_data = {'target': None, 'status': 'active'}
        self.compromised = False
        self.gnss_denied = False
        self.nav = None
        install(self, grade=grade)
        self.nav.s[0], self.nav.s[1] = x, z
        self.drain = BatteryDrain(CATALOG[frame], time_scale=time_scale)
        self.cruise = cruise
        self.nav_error = 0.0
        self.nav_sigma = 0.0
        self.landing_delay = 0.0
        self.wind = wind

    def pct_per_s(self):
        return self.drain.pct_per_s(math.hypot(self.velocity.x, self.velocity.z))

    def reactivate(self):
        if self.state in ('landed', 'landing') and self.battery > config.BATTERY_LOW_THRESHOLD:
            self.state = 'takeoff'
            return True
        return False

    def start_rth(self):
        if self.state == 'flying':
            self.state = 'rth'

    def move(self, dt, wind_force=None):
        s = self.state
        if s == 'destroyed':
            return
        if s == 'grounded':
            self.takeoff_delay -= dt
            if self.takeoff_delay <= 0:
                self.state = 'takeoff'
            return
        if s == 'takeoff':
            next_y = min(self.target_flight_height, self.position.y + self.CLIMB * dt)
            self.position = Vec3(self.position.x, next_y, self.position.z)
            self.battery = max(0.0, self.battery - self.drain.pct_per_s(0.0) * dt)
            if next_y >= self.target_flight_height:
                self.state = 'flying'
            return
        if s == 'landed':
            self.battery = min(100.0, self.battery + config.BATTERY_CHARGE_RATE * dt)
            return
        if s == 'landing':
            self.velocity = Vec3(0, 0, 0)
            self.position = Vec3(self.position.x, max(0.3, self.position.y - self.DESCENT * dt), self.position.z)
            if self.position.y <= 0.3 + 1e-6:
                self.state = 'landed'
            return
        if s == 'rth':
            est = nav_pos(self)
            to = Vec3(self.home_position.x - est.x, 0, self.home_position.z - est.z)
            dist = to.length()
            if dist > 1.5:
                v = to.normalized() * self.cruise
                self.velocity = Vec3(v.x, 0, v.z)
            else:
                self.state = 'landing'
                self.velocity = Vec3(0, 0, 0)
                return
        # flying / rth horizontal motion (+ wind drift: VIO sees the real ground motion)
        w = self.wind.get_force() if self.wind is not None else (wind_force or Vec3(0, 0, 0))
        self.position = Vec3(self.position.x + (self.velocity.x + w.x) * dt, self.target_flight_height, self.position.z + (self.velocity.z + w.z) * dt)
        self.battery = max(0.0, self.battery - self.pct_per_s() * dt)
        if self.battery <= 0.0:                                  # dead battery: falls (counted as loss in metrics)
            self.state = 'destroyed'


class Wind:
    """Mean wind + OU gusts (m/s), shared by the swarm."""
    def __init__(self, mean=(1.0, 0.5), sigma=0.6, tau=5.0):
        self.mean, self.sigma, self.tau = mean, sigma, tau
        self.gx = self.gz = 0.0

    def update(self, dt):
        a = math.sqrt(2 * dt / self.tau) * self.sigma
        self.gx += -self.gx / self.tau * dt + a * random.gauss(0, 1)
        self.gz += -self.gz / self.tau * dt + a * random.gauss(0, 1)

    def get_force(self):
        return Vec3(self.mean[0] + self.gx, 0, self.mean[1] + self.gz)


def make_swarm(n, reserves=0, seed=1, frame='small_quad', time_scale=1.0, cruise=8.0, height=30.0, spacing=6.0,
               grade='vio', anchors=0, cfg=None, profile='FULL', wind=True):
    random.seed(seed)
    import crypto_identity
    crypto_identity.reset_default_authority()
    cols = max(1, int(math.ceil(math.sqrt(n + reserves))))
    w = Wind() if wind else None
    drones = []
    for k in range(n + reserves):
        x, z = (k % cols) * spacing - 20, (k // cols) * spacing - 20
        g = 'tactical' if k < anchors else grade
        drones.append(OpsDrone(k, x, z, height=height + (k % 4) * 3.0, frame=frame, grade=g, reserve=(k >= n), time_scale=time_scale,
                               cruise=cruise, wind=w))
    cfg = cfg or OpsConfig(speed=cruise)
    eng = OpsEngine(drones, cfg=cfg, profile=profile, pct_per_s=lambda d: d.pct_per_s() if d.state == 'flying' and d.velocity.length() > 0.1 else d.drain.pct_per_s(cfg.speed), seed=seed)
    eng.wind = w
    return eng, drones


def tick(eng, dt):
    eng.step(dt)
    if getattr(eng, 'wind', None) is not None:
        eng.wind.update(dt)
    for d in eng.alive():
        if not eng.blackbox.controls(d):
            d.move(dt)
    update_swarm_navigation(eng._alive_list if hasattr(eng, '_alive_list') else eng.alive(), dt, eng.links)
    eng.post(dt)


def run(eng, seconds, dt=0.1, timeline=(), probe=None, probe_every=1.0):
    """timeline: [(t, fn(eng))]; probe(eng,t) called every probe_every s. Returns probe results."""
    events = sorted(timeline, key=lambda e: e[0])
    out, nxt = [], 0.0
    ei = 0
    t = 0.0
    while t < seconds:
        while ei < len(events) and events[ei][0] <= t:
            events[ei][1](eng)
            ei += 1
        tick(eng, dt)
        t += dt
        if probe and t >= nxt:
            nxt += probe_every
            out.append(probe(eng, t))
    return out


def nav_error_stats(eng):
    errs = [d.nav_error for d in eng.alive() if d.state == 'flying']
    if not errs:
        return 0.0, 0.0
    return sum(errs) / len(errs), max(errs)


def demo(seed=5, profile=None, sector=None, plugin=None, seconds=600):
    """Env (SWARMOS_BUILD_MODE / SWARMOS_SECTORS) sirf is call ke dauran set rehta hai; baad me restore."""
    import os
    keys = ('SWARMOS_BUILD_MODE', 'SWARMOS_SECTORS')
    saved = {k: os.environ.get(k) for k in keys}
    try:
        return _demo(seed, profile, sector, plugin, seconds)
    finally:
        for k, v in saved.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v


def _demo(seed, profile, sector, plugin, seconds):
    """Scripted 5-trigger demo without a window.
        python -m ops.headless                                        # generic (FULL) demo, pehle jaisa
        python -m ops.headless --profile civilian --sector <packaged-sector>
        SWARMOS_BUILD_MODE=CIVILIAN SWARMOS_SECTORS=agri python -m ops.headless   # env se bhi wahi
    """
    import os
    import plugins
    import profiles
    from ops import sector_demo
    if profile:
        os.environ['SWARMOS_BUILD_MODE'] = profiles._norm(profile)
    if sector:
        os.environ['SWARMOS_SECTORS'] = sector
    prof = profiles.build_mode()
    found = plugins.discover(prof)
    sector_mode = prof != 'FULL' or profiles.allowed_sectors() is not None or plugin is not None
    spec, mission = None, None
    if sector_mode:
        if not found:
            raise SystemExit(f"no plugin for profile={prof} sector={sector or profiles.allowed_sectors()}")
        if plugin is not None and plugin not in found:
            raise SystemExit(f"plugin {plugin!r} not available; choose from {sorted(found)}")
        pid = plugin or sorted(found)[0]
        spec = found[pid]
        if len(found) > 1 and plugin is None:
            print(f"(note: {len(found)} plugins in this selection {sorted(found)}; running {pid}. Use --plugin or --sector to pick)")
        mission = spec.mission(n_drones=8, passes=6)      # corridor plugins: lambi patrol; area plugins ignore passes
        print(f"Profile: {profiles.label(prof)} | Sector: {spec.sector} | Plugin: {spec.id} — {spec.title}")
    eng, ds = make_swarm(8, reserves=1, seed=seed, time_scale=2.0, profile=prof)
    if spec is not None:
        if spec.configure:
            spec.configure(eng)
        launch = lambda e: e.upload_mission(dict(mission, plugin_id=spec.id))
        threat_at = sector_demo.anomaly_spot(mission, rng=random.Random(seed + 99))
        kinds = tuple(spec.anomaly_kinds) or ('intruder',)
        planted = []
        for i, kd in enumerate(kinds):                      # har sector-kind mission ki apni geometry par
            pt = sector_demo.anomaly_spot(mission, rng=random.Random(seed + i))
            planted.append((kd, eng.spawn_anomaly(pt, kind=kd), pt))
        if (spec.extra or {}).get('sensor') == 'thermal':        # SAR: a survivor counts only if the thermal detector (size/dT/persistence gated) finds it
            from hw import thermal
            eng.world_decoys = [{'pos': sector_demo.anomaly_spot(mission, rng=random.Random(seed + 500 + i)), 'dT': 3.5, 'size_m': (3.0, 2.5)} for i in range(3)]
            eng.detector = thermal.engine_detector(eng, decoys=eng.world_decoys, seed=seed)
            print("Thermal sensor active: LWIR detector, 3 hot decoys (sun-warmed rocks) planted")
        print("Planted anomalies:", ", ".join(f"{k}@({p[0]:.0f},{p[1]:.0f})" for k, _, p in planted))
    else:
        spec_dict = {'kind': 'area_coverage', 'rect': (-150, -100, 150, 100), 'n_strips': 8, 'swath': 5}
        launch = lambda e: e.upload_mission(dict(spec_dict))
        threat_at, planted = (20.0, 10.0), []
    steps = [
        (0, "1. MISSION UPLOAD", launch),
        (25, "2. GPS + GROUND LINK CUT", lambda e: (e.cut_gps(True), e.cut_ground_link(True))),
        (45, "3. THREAT SPAWN", lambda e: e.spawn_threat(tuple(threat_at))),
        (70, "   threat leaves", lambda e: e.clear_threat('T1')),
        (85, "4a. DRONE HACK (captured key)", lambda e: e.hack(5, offset=(70.0, 0.0))),
        (125, "4b. DRONE KILL", lambda e: e.kill(3)),
        (150, "   GPS + link restored", lambda e: (e.cut_gps(False), e.cut_ground_link(False))),
    ]
    t, done = 0.0, set()
    while t < seconds:
        for st, label, fn in steps:
            if t >= st and st not in done:
                done.add(st); fn(eng); print(f"\n[t={t:5.0f}s] {label}")
                for line in eng.hud():
                    print("   ", line)
        tick(eng, 0.1); t += 0.1
        if int(t * 10) % 600 == 0:
            print(f"[t={t:5.0f}s] " + " | ".join(eng.hud()[4:5]))
    print("\nFINAL HUD:")
    for line in eng.hud():
        print("   ", line)
    if planted:
        print("\nSECTOR ANOMALY RESULT (plugin ke apne kinds):")
        for kd, aid, pt in planted:
            hit = [a for a in eng.alerts if f"({kd})" in a[1]]
            print(f"   {kd:<26} {'DETECTED t=%.0fs by D%s' % (hit[0][0], hit[0][2]) if hit else 'not reached in this run'}")
    seen, tl = set(), []
    for e in eng.events:                                   # first occurrence of each key event
        key = e[2].split('|')[0] + '|' + (e[2].split('|')[1] if e[2].count('|') else '')
        if any(k in e[2] for k in ('THREAT_CONFIRMED', 'THREAT_CLEARED', 'DRONE_LOST', 'KEY_REVOKED', 'BATTERY_ROTATE', 'RELIEF', 'RTH_SYNC')) and key not in seen:
            seen.add(key); tl.append((e[0], e[2][:48]))
    if getattr(eng.detector, 'stats', None):
        print('thermal detector:', eng.detector.stats)
    print('key events (first occurrence):', tl)
    print("events:", len(eng.events), "| rejects:", eng.rejects, "| min separation m:", round(eng.stats['min_sep'], 2))
    return eng


if __name__ == '__main__':
    import argparse
    ap = argparse.ArgumentParser(description="SwarmOS headless demo (window-less)")
    ap.add_argument('--profile', help="civilian | defence | full (default: env SWARMOS_BUILD_MODE, else FULL)")
    ap.add_argument('--sector', help="sector available in this build (comma list ok)")
    ap.add_argument('--plugin', help="exact plugin id when a sector has more than one")
    ap.add_argument('--seed', type=int, default=5)
    ap.add_argument('--seconds', type=int, default=600)
    ap.add_argument('--list', action='store_true', help="list plugins/sectors for the chosen profile and exit")
    args = ap.parse_args()
    if args.list:
        import os, plugins, profiles
        if args.profile:
            os.environ['SWARMOS_BUILD_MODE'] = profiles._norm(args.profile)
        for k, v in sorted(plugins.discover(profiles.build_mode()).items()):
            print(f"{v.sector:<22} {k:<26} anomalies: {', '.join(v.anomaly_kinds)}")
        raise SystemExit(0)
    demo(seed=args.seed, profile=args.profile, sector=args.sector, plugin=args.plugin, seconds=args.seconds)

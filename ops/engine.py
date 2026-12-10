"""
ops/engine.py — SwarmOS Ops Engine: decentralized mission execution (brief points E, J, K)
===========================================================================================
Koi master node nahi. Har drone ka apna `Agent` hai jo sirf mesh se aaye messages + apne sensors se kaam karta hai:

 * Mission upload      : operator-signed MISSION (Ed25519) — forged/unsigned reject. Har agent SAME tasks deterministically
                         compute karta hai (area split / corridor split / formation patrol) — koi central planner nahi.
 * Task allocation    : CBAA (Consensus-Based Auction Algorithm) — bid = battery & distance (& feasibility), conflict =
                         higher bid wins (tie: lower id). Orphaned tasks (epoch++) re-auction hote hain, progress preserved.
 * Self-healing       : heartbeat miss (3 x 0.2 s) => peer lost => uske tasks release => neighbours CBAA se claim.
 * Battery rotation   : low battery drone apna task release karke RTH; high-battery reserve launch hoke wahin se resume.
 * Threat response    : (NON-KINETIC) k independent reports => THREAT_CONFIRMED (ledger) => 2 best-scored drones
                         standoff ring pe track/contain karte hain; baaki surveillance continue. Koi strike/ram nahi.
 * Link-loss autonomy : ground link JAMMED => mission chalta rehta hai (mesh alag, FHSS); GPS cut => nav_modes DENIED.
 * Captured/hacked    : forged msg => MAC/signature door pe reject; valid-key captured drone => trust.py plausibility ->
                         quorum -> key revocation -> uske tasks reclaim.
 * Ledger (K)          : SHA-256 + Ed25519 DAG pe sirf key events: MISSION_CMD, THREAT_CONFIRMED, DRONE_LOST, KEY_REVOKED,
                         TASK_DONE, ANOMALY, RTH_SYNC.
Duck-typed drones: .id .position .velocity .state .battery .dag .nav .home_position .move() .reactivate() .start_rth()
"""
import hashlib
import json
import math
import random
from collections import deque
from dataclasses import dataclass, field

import numpy as np
from ursina import Vec3

import config
from blackbox_alert import Blackbox, KIND as EMERGENCY_BURST
from dag_consensus import sync_dags_hardened
from navigation import nav_pos, nav_target
from nav_modes import NavModeSupervisor
from trust import TrustManager, Corroboration, gossip, bft_params
from ops.mesh import Mesh, make_msg, verify_msg
from ops.agent_perception import AgentPerception, CONFIRM_CONFIDENCE
from ops import tasks as T
from perception_plugin import SwarmMode

NEG = -1e9


@dataclass
class OpsConfig:
    comm_range: float = 120.0
    speed: float = 8.0
    swath: float = 20.0
    wp_tol: float = 3.0
    sep_radius: float = 4.0
    detect_range: float = 4.0         # point-sensor reach (corridor patrol, threats, non-survey missions)
    side_overlap: float = 0.3         # survey side-lap between adjacent sweep rows (photogrammetry practice 0.2-0.3)
    threat_sense: float = 60.0
    standoff: float = 25.0
    uwb_range: float = 100.0
    hb: float = config.OPS_HEARTBEAT_S
    miss: int = config.OPS_HEARTBEAT_MISS
    cbaa_period: float = 0.4
    max_bundle: int = 2
    swap_pct: float = config.OPS_SWAP_BATTERY
    rth_pct: float = config.OPS_RTH_BATTERY
    reserve_min_pct: float = 60.0
    sync_period: float = 1.0
    gossip_period: float = 1.0
    base: tuple = (0.0, 0.0)
    formation_spacing: float = 8.0
    k_confirm: int = 2
    max_captured: int = 1            # threat model: swarm tolerates this many captured drones (revocation quorum = 2f+1 = 3)
    ground_range: float = 400.0
    w_batt: float = config.OPS_BID_BATTERY_W
    w_dist: float = config.OPS_BID_DISTANCE_W
    evidence_bw: float = 200_000.0     # bytes/s drone -> command center when inside ground_range and the ground link is up
    evidence_store_mb: float = 256.0
    refill_s: float = 20.0             # ground turnaround to refill a spray tank
    home_latlon: tuple = None          # (lat, lon) of base -> alerts/reports carry exact GPS (geo.LocalFrame); None = local metres only

    @classmethod
    def ursina_scale(cls):
        """Live Ursina demo: 40x40 world, DRONE_SPEED 4."""
        return cls(comm_range=14.0, speed=3.5, swath=4.0, wp_tol=0.8, sep_radius=1.2, detect_range=1.6, threat_sense=22.0,
                   standoff=config.OPS_STANDOFF_M, uwb_range=30.0, formation_spacing=2.5, ground_range=60.0,
                   base=(0.0, 0.0))


class Agent:
    def __init__(self, eng, drone):
        self.e, self.d, self.id = eng, drone, str(drone.id)
        self.peers = {}
        self.mesh_state = {}
        self.tasks = {}
        self.ts = {}
        self.my = []
        self.mission = None
        self.sprayer = None
        self.seen = set()
        self.lost = set()
        from evidence import EvidenceStore, CRITICAL_KINDS
        self.evidence = EvidenceStore(self.d.id, int(self.e.cfg.evidence_store_mb * 1024 * 1024))
        self._faults_logged = set()
        self.lost_t = {}                  # pid -> declaration time (gossiped in CBAA; entries expire 15 s unless re-declared)
        self.lost_logged = set()
        self.trust = TrustManager(self.id, drone.dag, f_max=eng.cfg.max_captured)
        k = max(eng.cfg.k_confirm, 1)
        self.corro = Corroboration(k)
        self.threat_est = {}
        self.threat_roles = set()
        self.cleared = {}
        self.anom_seen = set()
        self.hb_t = random.random() * eng.cfg.hb
        self.cb_t = random.random() * eng.cfg.cbaa_period
        self.cb_force = False
        self.rep_t = 0.0
        self.is_gateway = False
        self.captured = None
        self.wp_dwell = 0.0
        self._iso_t0 = 0.0
        self.perception = AgentPerception(self)

    # ------------------------------------------------------------------ messaging
    def send(self, kind, body, ttl=0, msg_id=None):
        m = make_msg(self.d, kind, body, ttl=ttl, msg_id=msg_id)
        self.seen.add(m['id'])
        self.e.radio(self, m)

    def on_message(self, m):
        ok, why = verify_msg(m)
        if not ok:
            self.e.rejects[why] = self.e.rejects.get(why, 0) + 1
            return
        if m['id'] in self.seen:
            return
        src = m['src']
        if src != 'OPERATOR' and (src in self.d.dag.revoked):
            self.e.rejects['revoked-sender'] = self.e.rejects.get('revoked-sender', 0) + 1
            return
        self.seen.add(m['id'])
        kind, b = m['kind'], m['body']
        if kind == EMERGENCY_BURST:
            self.e.blackbox.accept(self, m)
            return
        if kind == 'SAR_ASSIST':
            if self.e.workflow is not None:
                self.e.workflow.receive_assist(self, src, b)
        if kind == 'HB':
            self._on_hb(src, b)
            return
        if kind in ('PERCEPTION_SAMPLE', 'INSPECTION'):
            self.perception.receive(kind, src, b, self.e.t)
            return
        if kind in ('VIO', 'BATTERY', 'DAG'):
            self.mesh_state.setdefault(src, {})[kind] = b
            self.mesh_state[src]['received_at'] = self.e.t
            if m['ttl'] > 0:
                forwarded = dict(m)
                forwarded['ttl'] = m['ttl'] - 1
                self.e.radio(self, forwarded)
            return
        if kind == 'MISSION':
            self._adopt(b)
        elif kind == 'CBAA':
            self._merge(b['ts'], b.get('lost', {}))
        elif kind == 'THREAT':
            self._on_threat(src, b)
        elif kind == 'REPORT':
            self._on_report(b)
        if m['ttl'] > 0:
            m2 = dict(m)
            m2['ttl'] = m['ttl'] - 1
            self.e.radio(self, m2)

    # ------------------------------------------------------------------ heartbeat + peers
    def _hb(self, t):
        p = nav_pos(self.d)
        pos = [round(p.x, 2), round(p.z, 2)]
        if self.captured:                                   # captured drone lies about its position (valid key!)
            pos = [pos[0] + self.captured['dx'], pos[1] + self.captured['dz']]
        self.send('HB', {'p': pos, 'b': round(self.d.battery, 1), 's': self.d.state, 'sg': round(getattr(self.d, 'nav_sigma', 0.0), 2),
                         'm': getattr(self.d, 'nav_mode', '?'), 'ts': round(t, 3), 'tk': list(self.my),
                         'pr': {tid: self.ts[tid]['progress'] for tid in self.my if tid in self.ts}, 'gw': self.is_gateway})

    def _on_hb(self, src, b):
        t = self.e.t
        if src in self.lost:
            self.lost.discard(src)
            self.lost_t.pop(src, None)
        me0 = nav_pos(self.d)
        self.peers[src] = {'t': t, 'p': b['p'], 'b': b['b'], 's': b['s'], 'sg': b['sg'], 'm': b['m'], 'tk': b['tk'],
                           'd': math.hypot(b['p'][0] - me0.x, b['p'][1] - me0.z)}   # distance AT last contact (range-edge != lost)
        for tid, pr in b['pr'].items():                     # replicate progress
            r = self.ts.get(tid)
            if r and pr > r['progress']:
                r['progress'] = pr
        # plausibility cross-check with my own UWB range to that peer (captured-drone detection)
        pd = self.e.by_id.get(src)
        if pd is not None and pd.state in ('flying', 'takeoff'):
            true_r = math.hypot(pd.position.x - self.d.position.x, pd.position.z - self.d.position.z)
            if true_r <= self.e.cfg.uwb_range:
                meas = true_r + random.gauss(0, 0.1)
                me = nav_pos(self.d)
                s1, s2 = min(getattr(self.d, 'nav_sigma', 0.0), 12.0), min(b['sg'], 12.0)
                age = max(0.0, t - b.get('ts', t))                 # claim is 'age' s old: both drones moved meanwhile
                tol = 4 * math.sqrt(s1 * s1 + s2 * s2 + 0.01) + 0.5 + 2.6 * self.e.cfg.speed * age + 0.3 * self.e.cfg.speed
                self.trust.observe_position_claim(src, b['p'], (me.x, me.z), meas, tol, now=t)
                v = self.trust.maybe_vote(src, t)

    def _check_peers(self, t):
        cfg = self.e.cfg
        me = nav_pos(self.d)
        for pid, p in list(self.peers.items()):
            if pid in self.lost:
                continue
            silent = t - p['t']
            near = p['d'] < cfg.comm_range - 2.6 * cfg.speed * cfg.hb * cfg.miss - 2.0   # could NOT have left radio range in the silent window
            revoked = pid in self.d.dag.revoked
            if (silent > cfg.hb * cfg.miss and near) or revoked:
                self.lost.add(pid)
                self.lost_t[pid] = t
                why = 'KEY_REVOKED' if revoked else 'DRONE_LOST'
                if pid not in self.lost_logged:
                    self.lost_logged.add(pid)
                    self.e.log_event(self.d, f"{why}|{pid}|t={t:.1f}")
                self.e.note_lost(pid, self.id, t, why)
                for tid, r in self.ts.items():
                    if r['z'] == pid and not r['done']:
                        self._release(tid, keep_progress=True)

    # ------------------------------------------------------------------ mission / tasks
    def _adopt(self, spec):
        if self.mission and self.mission['id'] == spec['id']:
            return
        self.mission = spec
        self.perception = AgentPerception(self, spec.get('plugin_id'))
        self.tasks, self.ts, self.my = {}, {}, []
        kind = spec['kind']
        if kind == 'area_coverage':
            defs = T.split_area(tuple(spec['rect']), spec['n_strips'], spec.get('swath', self.e.cfg.swath),
                                overlap=spec.get('overlap', self.e.cfg.side_overlap))
        elif kind == 'polygon_coverage':
            sp = spec.get('spray') or {}
            defs = T.split_polygon(spec['polygon'], spec['n_strips'], spec.get('swath', self.e.cfg.swath),
                                   overlap=spec.get('overlap', 0.0), inset=spec.get('inset', 0.0), runin=spec.get('runin', 0.0))
        elif kind == 'corridor':
            defs = T.split_corridor([tuple(p) for p in spec['polyline']], spec['n_strips'], spec.get('passes', 2))
        else:
            defs = []
        for tk in defs:
            self.tasks[tk.id] = tk
            self.ts[tk.id] = {'epoch': 0, 'y': NEG, 'z': None, 'done': False, 'progress': 0}
        h = hashlib.sha256(json.dumps(spec, sort_keys=True, default=str).encode()).hexdigest()[:16]
        self.e.log_event(self.d, f"MISSION_CMD|{spec['id']}|{kind}|sha256={h}")
        self.sprayer = None
        if spec.get('spray'):
            from ops import spray as SP
            sp = spec['spray']
            sw = spec.get('swath', self.e.cfg.swath)
            self.sprayer = SP.Sprayer(tank_l=sp['tank_l'], rate_l_ha=sp['rate_l_ha'], swath=sw,
                                      nozzle_height_m=sp.get('nozzle_height_m', 3.0), pitch=sw * (1.0 - spec.get('overlap', 0.0)))
            if self.e.spray_cov is None:
                self.e.spray_cov = SP.CoverageMap(spec['polygon'], cell=sp.get('cell_m', 2.0))
        self.cb_force = True

    def _remaining_len(self, tid):
        tk, p = self.tasks[tid], self.ts[tid]['progress']
        wps = tk.waypoints[p:]
        return sum(math.dist(wps[i], wps[i + 1]) for i in range(len(wps) - 1)) if len(wps) > 1 else 0.0

    def _score(self, tid):
        cfg, d = self.e.cfg, self.d
        tk, r = self.tasks[tid], self.ts[tid]
        me = nav_pos(d)
        wp = tk.waypoints[min(r['progress'], len(tk.waypoints) - 1)] if tk.waypoints else cfg.base
        dist = math.hypot(wp[0] - me.x, wp[1] - me.z)
        diag = self.e.diag or 100.0
        need_s = (self._remaining_len(tid) + dist) / max(cfg.speed, 0.1) if tk.kind != 'shadow' else 60.0
        need_pct = need_s * self.e.pct_per_s(d) * 1.25 + cfg.rth_pct
        if self.sprayer and tk.kind != 'shadow' and self.sprayer.remaining < sum(self._tank_need(x) for x in self.my) + self._tank_need(tid):
            return NEG            # row-level tank budget: never start a row the tank cannot finish (relief / refill instead)
        if d.battery < min(need_pct, 80.0) and tk.kind != 'shadow':
            return NEG            # can't make real progress: don't bid (tasks > 1 battery: need >=80%; relief resumes via rotation)
        s = cfg.w_batt * d.battery / 100.0 + cfg.w_dist * (1.0 - min(dist / diag, 1.0)) - 0.05 * len(self.my)
        if r['z'] == self.id:
            s += 0.15
        return s

    def _tank_need(self, tid):
        """Litres needed to finish the working legs of this task (row-level tank budgeting; +10% reserve)."""
        sp, tk, p = self.sprayer, self.tasks[tid], self.ts[tid]['progress']
        on = tk.meta.get('leg_on')
        if sp is None or not on:
            return 0.0
        wl = sum(math.dist(tk.waypoints[k - 1], tk.waypoints[k]) for k in range(max(p, 1), len(tk.waypoints)) if on[k])
        return 1.1 * wl * sp.rate_l_ha * 1e-4 * (sp.pitch or sp.swath)

    def _release(self, tid, keep_progress=True):
        r = self.ts[tid]
        r['epoch'] += 1
        r['y'], r['z'] = NEG, None
        if tid in self.my:
            self.my.remove(tid)
        self.cb_force = True

    def _can_fly(self):
        d, cfg = self.d, self.e.cfg
        if self.sprayer and self.sprayer.empty:
            return False                              # empty tank: refill first, do not re-bid for rows
        if d.state in ('flying', 'takeoff', 'grounded'):
            return d.battery > cfg.rth_pct + 3
        return d.state in ('landed',) and d.battery >= cfg.reserve_min_pct and not self.captured

    def _auction(self, t):
        cfg = self.e.cfg
        if not self._can_fly() or not self.tasks or self.perception.active(t):
            return
        for _ in range(cfg.max_bundle):
            best, best_s = None, NEG
            for tid, r in self.ts.items():
                if r['done'] or tid in self.my or (r['z'] in self.lost):
                    continue
                if r['z'] is not None and r['z'] != self.id and r['progress'] > 0:
                    continue                                       # work already started: owner is committed (only release/loss frees it)
                tk = self.tasks[tid]
                orphan = r['epoch'] > 0 or tk.priority > 0
                if len(self.my) >= (cfg.max_bundle if orphan else 1) and tk.priority == 0:
                    continue
                if self.d.state == 'landed' and not orphan:
                    continue                                       # reserves only take orphaned / role tasks
                s = self._score(tid)
                if s <= NEG / 2:
                    continue
                if r['z'] is None or s > r['y'] or (s == r['y'] and self.id < str(r['z'])):
                    if s > best_s:
                        best, best_s = tid, s
            if best is None:
                break
            tk = self.tasks[best]
            if tk.priority > 0:                       # role preempts coverage: hand coverage tasks back (orphan, progress kept)
                for low in [x for x in self.my if self.tasks[x].priority < tk.priority]:
                    self._release(low)
            r = self.ts[best]
            r['y'], r['z'] = best_s, self.id
            self.my.append(best)
            self.cb_force = True
            self.e.note_claim(best, self.id, t)
            if self.d.state == 'landed':
                self.e.launch(self.d)
                self.e.log_event(self.d, f"RELIEF_LAUNCH|{self.id}|{best}")

    def _merge(self, remote, remote_lost=None):
        changed = False
        for pid, td in (remote_lost or {}).items():
            if pid == self.id or pid in self.lost:
                continue
            if td > self.peers.get(pid, {}).get('t', -1.0):       # declared AFTER I last heard it => believe (relay of loss)
                self.lost.add(pid)
                self.lost_t[pid] = td
                for tid, r in self.ts.items():
                    if r['z'] == pid and not r['done']:
                        self._release(tid)
                changed = True
        for tid, (ep, y, z, done, prog) in remote.items():
            loc = self.ts.get(tid)
            if loc is None:
                continue
            if done and not loc['done']:
                loc['done'] = True
                changed = True
            if prog > loc['progress']:
                loc['progress'] = prog
            if ep > loc['epoch']:
                loc['epoch'], loc['y'], loc['z'] = ep, y, z
                changed = True
            elif ep == loc['epoch']:
                if y > loc['y'] or (y == loc['y'] and z is not None and (loc['z'] is None or str(z) < str(loc['z']))):
                    if (loc['y'], loc['z']) != (y, z):
                        loc['y'], loc['z'] = y, z
                        changed = True
            if tid in self.my and loc['z'] != self.id:
                self.my.remove(tid)
        if changed:
            self.cb_force = True

    def _cbaa_msg(self):
        return {'ts': {tid: [r['epoch'], r['y'], r['z'], r['done'], r['progress']] for tid, r in self.ts.items()},
                'lost': {pid: round(td, 2) for pid, td in self.lost_t.items()}}

    # ------------------------------------------------------------------ threat (non-kinetic)
    def _on_threat(self, src, b):
        tid = b['tid']
        if tid in self.cleared:
            return                                              # expired/cleared threat: ignore late echoes
        est = self.threat_est.setdefault(tid, {'p': b['p'], 'v': b.get('v', [0, 0]), 't': self.e.t})
        a = 0.5
        est['p'] = [est['p'][0] * (1 - a) + b['p'][0] * a, est['p'][1] * (1 - a) + b['p'][1] * a]
        est['t'] = self.e.t
        if self.corro.add(src, tid, revoked=self.d.dag.revoked) and tid not in self.threat_roles:
            self.threat_roles.add(tid)
            self.e.log_event(self.d, f"THREAT_CONFIRMED|{tid}|k={self.corro.k}")
            self.e.note_threat_confirmed(tid, self.id, self.e.t)
            for i in range(self.e.responder_slots):
                rid = f"shadow-{tid}-{i}"
                self.tasks[rid] = T.Task(rid, 'shadow', [], priority=1, meta={'tid': tid, 'slot': i})
                self.ts[rid] = {'epoch': 0, 'y': NEG, 'z': None, 'done': False, 'progress': 0}
            self.cb_force = True

    def _clear_threat(self, tid, t):
        self.cleared[tid] = t
        self.threat_roles.discard(tid)
        self.threat_est.pop(tid, None)
        self.corro.claims.pop(tid, None)
        for k in [k for k in self.tasks if k.startswith(f"shadow-{tid}-")]:
            if k in self.my:
                self.my.remove(k)
            self.tasks.pop(k, None)
            self.ts.pop(k, None)
        self.e.log_event(self.d, f"THREAT_CLEARED|{tid}")
        self.cb_force = True

    def _sense_threats(self, t):
        d = self.d
        if self.captured:
            if t - self.rep_t > 1.0:                                  # captured drone invents a far-away threat
                self.rep_t = t
                self.send('THREAT', {'tid': 'FAKE-GHOST', 'p': [self.captured['dx'] * 2, self.captured['dz'] * 2]}, ttl=4)
            return
        if t - self.rep_t < 0.5:
            return
        for th in self.e.threats.values():
            tp = th['pos']
            dist = math.hypot(tp[0] - d.position.x, tp[1] - d.position.z)
            if dist <= self.e.cfg.threat_sense:
                self.rep_t = t
                me = nav_pos(d)
                rel = (tp[0] - d.position.x + random.gauss(0, 0.5), tp[1] - d.position.z + random.gauss(0, 0.5))
                self.send('THREAT', {'tid': th['id'], 'p': [me.x + rel[0], me.z + rel[1]]}, ttl=5)
                self._on_threat(self.id, {'tid': th['id'], 'p': [me.x + rel[0], me.z + rel[1]]})

    def _role_target(self, tk, t):
        est = self.threat_est.get(tk.meta['tid'])
        if est is None:
            return None
        cfg = self.e.cfg
        n = self.e.responder_slots
        ang = tk.meta['slot'] * (2 * math.pi / n) + t * (0.4 * cfg.speed / cfg.standoff)
        return (est['p'][0] + cfg.standoff * math.cos(ang), est['p'][1] + cfg.standoff * math.sin(ang)), est['p']

    # ------------------------------------------------------------------ anomaly (distance/trigger logic — AI plugs in via eng.detector)
    def _detect_radius(self):
        """Sensor reach. Area-coverage sweep: the mission's swath IS the camera/sensor footprint width, so the cross-track
        reach is swath/2 (inscribed circle of the footprint = conservative). Otherwise the fixed point-sensor detect_range."""
        m = self.mission
        if m and m.get('kind') in ('area_coverage', 'polygon_coverage'):
            return max(self.e.cfg.detect_range, 0.5 * float(m.get('swath', self.e.cfg.swath)))
        return self.e.cfg.detect_range

    def _scan_anomalies(self, t, *, transit=False):
        d = self.d
        perception = self.perception
        reach = self._detect_radius()
        inspection = perception.inspection
        finishing = inspection is not None and not perception.active(t)
        for anomaly in self.e.world_anomalies:
            aid, kind = anomaly['id'], anomaly['kind']
            if aid in self.anom_seen or aid in perception.confirmed:
                continue
            offset = (anomaly['pos'][0] - d.position.x, anomaly['pos'][1] - d.position.z)
            if math.hypot(*offset) > reach or not self.e.detector(self, anomaly):
                continue
            if kind in perception.sensor.diagnostics:
                diagnostic = perception.sensor.observe_diagnostic(kind, offset, reach, anomaly.get('sensor_readings'))
                if diagnostic is not None:
                    perception.note_diagnostic(diagnostic, t)
            observation = None
            if kind in perception.sensor.rules:
                if transit or perception.being_inspected(aid, t):
                    continue
                observation = perception.sensor.observe(kind, offset, reach, anomaly.get('sensor_readings'))
                if observation is None:
                    continue
                if inspection is not None and aid == inspection.aid:
                    if finishing and observation.confidence >= CONFIRM_CONFIDENCE:
                        perception.finish(t, observation)
                    else:
                        continue
                elif observation.priority and observation.confidence >= CONFIRM_CONFIDENCE:
                    if inspection is not None:
                        continue
                    if perception.can_inspect(t):
                        perception.start(aid, observation, t)
                        break
            self._report_anomaly(t, aid, kind, offset, observation)
        if finishing and perception.inspection is inspection:
            perception.finish(t)

    def _report_anomaly(self, t, aid, kind, offset, observation, *, exact_loc=None, details=None):
        d = self.d
        self.anom_seen.add(aid)
        me = nav_pos(d)
        noise = 0.08 if observation else 0.3
        loc = exact_loc if exact_loc is not None else (
            round(me.x + offset[0] + random.gauss(0, noise), 1),
            round(me.z + offset[1] + random.gauss(0, noise), 1),
        )
        photo = hashlib.sha256(f"frame:{aid}:{t:.2f}:{self.id}".encode()).hexdigest()[:10]
        gps = self.e.to_latlon(loc)
        label = observation.label if observation else kind
        text = f"ANOMALY DETECTED ({kind}) | Photo Captured [{photo}] | Location: {loc}"
        if gps:
            text += f" GPS: {gps[0]:.6f},{gps[1]:.6f}"
        if observation:
            text += f" | {label} ({observation.confidence:.0%})"
        if not details or not details.get('relay_to_gcs'):
            self.e.alerts.append((t, text + " Sent", self.id))
        body = {'aid': aid, 'kind': kind, 'loc': list(loc), 'photo': photo, 'by': self.id}
        if gps:
            body['gps'] = [round(gps[0], 7), round(gps[1], 7)]
        event = f"ANOMALY|{aid}|{kind}|{loc}|photo={photo}"
        if observation:
            body.update(mission=self.perception.mission_id, label=label, sensor=observation.sensor,
                        confidence=round(observation.confidence, 2))
            if observation.sensor in ('NDVI', 'THERMAL'):
                body['reading'] = round(observation.reading, 2)
            self.perception.note_detection(label, loc, t)
            event += f"|{label}|confidence={body['confidence']:.2f}"
        if details:
            body.update(details)
        d.mission_data.setdefault('reports', []).append(body)
        if self.e.workflow is not None and details and details.get('relay_to_gcs'):
            self.e.workflow.receive_report(self, body)
        self.e.log_event(d, event)
        self.send('REPORT', body, ttl=6, msg_id=f"REP:{aid}")
        critical = kind in self._critical_kinds()
        payload = None
        if body.get('capture_mode') == 'close-up':
            from evidence import sim_payload

            payload = sim_payload(photo, 'photo', size=600_000)
        self.capture_evidence('photo', f'ANOMALY:{kind}', critical=critical or bool(observation and observation.priority),
                              loc=loc, payload=payload)
        if critical:
            self.capture_evidence('video', f"ANOMALY:{kind}", critical=True, loc=loc)

    # ------------------------------------------------------------------ evidence (photo/video) store-and-forward
    @staticmethod
    def _critical_kinds():
        from evidence import CRITICAL_KINDS
        return CRITICAL_KINDS

    def capture_evidence(self, kind, reason, critical=False, loc=None, payload=None):
        """Capture photo/video for a problem; its sha256 is committed to the signed DAG ledger (spreads over the mesh)."""
        me = nav_pos(self.d)
        pos = loc if loc is not None else (me.x, me.z)
        it = self.evidence.capture(kind, reason, pos, self.e.t, critical=critical, payload=payload)
        self.e.log_event(self.d, f"EVIDENCE|{it.eid}|{kind}|{reason}|sha={it.sha256[:16]}")
        self.e.operator_inbox.committed[it.eid] = it.sha256
        return it

    def report_fault(self, fault):
        """Drone's OWN problem (LOW_BATTERY, GNSS_LOST, ROUTE_BLOCKED ...): one photo per fault kind (+pose) to the operator."""
        if fault in self._faults_logged:
            return None
        self._faults_logged.add(fault)
        return self.capture_evidence('photo', f"FAULT:{fault}", critical=True)

    def _evidence_tick(self, dt):
        if not self.evidence.items:
            return
        base = self.e.cfg.base
        in_range = math.hypot(self.d.position.x - base[0], self.d.position.z - base[1]) <= self.e.cfg.ground_range
        link = self.e.ground_link_available and in_range and self.d.state != 'destroyed'
        done = self.evidence.flush(self.e.operator_inbox, link, self.e.cfg.evidence_bw, dt)
        for eid in done:
            self.e.stats['evidence_delivered'] = self.e.stats.get('evidence_delivered', 0) + 1
            self.e.events.append((round(self.e.t, 2), 'EVIDENCE', f"{eid} delivered to command center (sha256 verified)"))

    def _on_report(self, b):
        if b.get('label') and b.get('mission') == self.perception.mission_id:
            self.perception.confirmed.add(b['aid'])
        self.d.mission_data.setdefault('reports', [])
        if not any(r['aid'] == b['aid'] for r in self.d.mission_data['reports']):
            self.d.mission_data['reports'].append(b)
        if self.e.workflow is not None and b.get('relay_to_gcs'):
            self.e.workflow.receive_report(self, b)
        if self.is_gateway and self.e.online:
            self.e.push_cloud(b)

    # ------------------------------------------------------------------ control
    def tick(self, dt, t, *, transit=False, returning=False):
        d, cfg = self.d, self.e.cfg
        workflow = self.e.workflow
        operational = workflow is not None and self.mission is not None and self.mission['id'] == workflow.mission['id']
        if self.e.cut_gps_all and not getattr(d, 'gnss_denied', False):
            d.gnss_denied = True
        # heartbeat
        self.hb_t -= dt
        if self.hb_t <= 0:
            self.hb_t = cfg.hb
            self._hb(t)
        for pid in [p for p, td in self.lost_t.items() if t - td > 15.0]:      # tombstones expire (false 'lost' self-heals)
            self.lost.discard(pid)
            self.lost_t.pop(pid, None)
        self._check_peers(t)
        self._evidence_tick(dt)
        if getattr(d, 'gnss_denied', False) and d.state == 'flying':
            self.report_fault('GNSS_LOST')
        for tid in list(self.threat_roles):                      # autonomous threat expiry: no fresh reports for 5 s => roles released
            est = self.threat_est.get(tid)
            if est is None or t - est['t'] > 5.0:
                self._clear_threat(tid, t)
        # gateway election (decentralized: same view => same answer)
        cands = [(round(d.battery, 1), self.id)] + [(p['b'], pid) for pid, p in self.peers.items() if pid not in self.lost and t - p['t'] < 1.0 and p['s'] == 'flying']
        self.is_gateway = d.state == 'flying' and max(cands, key=lambda c: (c[0], c[1]))[1] == self.id
        # auction
        self.cb_t -= dt
        if self.cb_t <= 0 or self.cb_force:
            if self.cb_t <= 0:
                self.cb_t = cfg.cbaa_period
            if not returning and not operational:
                self._auction(t)
            if self.cb_force or self.cb_t == cfg.cbaa_period:
                self.send('CBAA', self._cbaa_msg())
                self.cb_force = False
        self._refill_tick(dt)
        if d.state in ('takeoff', 'flying', 'rth', 'landing'):
            self.perception.sample(t, share=d.state == 'flying' and not returning)
        if d.state != 'flying' or returning:
            self.perception.finish(t)
            return
        self._sense_threats(t)
        if operational:
            if not transit and workflow.handles(self):
                workflow.fly(self, dt)
            return
        if self.threat_active() or d.battery <= cfg.swap_pct:
            self.perception.finish(t)
        self._scan_anomalies(t, transit=transit)
        # battery rotation: low battery -> release tasks (relief claims them), go home
        if not transit:
            self._spray_tick(dt)
        tank_empty = bool(self.sprayer and self.sprayer.empty)
        if (d.battery <= cfg.swap_pct or tank_empty) and self.my:
            # v4.2 (point D): a TRACKER (shadow slot) below the low-battery threshold hands its containment slot over immediately
            # (released tasks are re-auctioned on the next CBAA round, cb_force) instead of holding it until it dies.
            had_shadow = any(self.tasks[x].kind == 'shadow' for x in self.my)
            self.report_fault('TANK_EMPTY' if tank_empty and d.battery > cfg.swap_pct else 'LOW_BATTERY')
            self.e.log_event(d, f"{'TANK_EMPTY' if tank_empty and d.battery > cfg.swap_pct else ('TRACKER_RELIEF' if had_shadow else 'BATTERY_ROTATE')}|{self.id}|bat={d.battery:.0f}")
            self.e.stats['rotations'] += 1
            for tid in list(self.my):
                self._release(tid)
            d.start_rth()
            return
        if (d.battery <= cfg.swap_pct or tank_empty) and not self.my and self.e.mission_active(self):
            d.start_rth()
            return
        if not transit or self.threat_active():
            if self.perception.active(t):
                sep = self._separation()
                damping = math.exp(-5.0 * dt)
                d.velocity = Vec3(d.velocity.x * damping + sep.x * 0.6, d.velocity.y,
                                  d.velocity.z * damping + sep.z * 0.6)
            else:
                self._steer(dt, t)

    def _steer(self, dt, t):
        d, cfg = self.d, self.e.cfg
        me = nav_pos(d)
        target, avoid = None, None
        for tid in self.my:
            tk = self.tasks.get(tid)
            if tk is None or self.ts[tid]['done']:
                continue
            if tk.kind == 'shadow':
                rt = self._role_target(tk, t)
                if rt:
                    target, avoid = rt[0], rt[1]
                break
        if target is None and self.mission and self.mission['kind'] == 'formation_patrol':
            target = self._formation_target(t)
        if target is None:
            for tid in list(self.my):
                tk, r = self.tasks[tid], self.ts[tid]
                if r['done'] or tk.kind == 'shadow':
                    continue
                while r['progress'] < len(tk.waypoints) and math.hypot(tk.waypoints[r['progress']][0] - me.x, tk.waypoints[r['progress']][1] - me.z) < cfg.wp_tol:
                    r['progress'] += 1
                if r['progress'] >= len(tk.waypoints):
                    r['done'] = True
                    self.my.remove(tid)
                    self.e.log_event(d, f"TASK_DONE|{tid}|by={self.id}")
                    self.cb_force = True
                    continue
                target = self._track_line(tk, r['progress'], me)
                break
        if target is None:
            if self.tasks and all(r['done'] for k, r in self.ts.items() if self.tasks[k].kind != 'shadow') and not self.threat_active():
                if not getattr(d, '_ops_rth_logged', False):
                    d._ops_rth_logged = True
                    self.e.log_event(d, f"RTH|{self.id}|mission-complete")
                d.start_rth()
            else:
                fresh = [1 for p in self.peers.values() if t - p['t'] < 2.0]
                if self.tasks and not fresh and t - getattr(self, '_iso_t0', t) > 3.0:
                    # isolated with an incomplete view (partition): rendezvous at base to re-sync done-flags / get relieved
                    bx, bz = cfg.base
                    vec = Vec3(bx - me.x, 0, bz - me.z)
                    if vec.length() > 1.0:
                        v = vec.normalized() * cfg.speed
                        d.velocity = Vec3(d.velocity.x * 0.6 + v.x * 0.4, d.velocity.y, d.velocity.z * 0.6 + v.z * 0.4)
                        return
                elif fresh:
                    self._iso_t0 = t
                d.velocity = d.velocity * 0.9                              # hold / loiter
            return
        # command in BELIEF frame (GPS-denied drift matters), then separation
        tgt = nav_target(d, Vec3(target[0], d.position.y, target[1]))
        vec = Vec3(tgt.x - d.position.x, 0, tgt.z - d.position.z)
        dist = vec.length()
        sp = min(cfg.speed * (1.6 if (self.mission and self.mission['kind'] == 'formation_patrol') else 1.0), dist / max(dt, 1e-3) * 0.8)
        v = vec.normalized() * sp if dist > 1e-6 else Vec3(0, 0, 0)
        if avoid is not None:                                              # never close inside 0.8*standoff of the threat
            ax, az = me.x - avoid[0], me.z - avoid[1]
            ad = math.hypot(ax, az)
            if ad < 0.8 * cfg.standoff and ad > 1e-6:
                v = v + Vec3(ax / ad, 0, az / ad) * cfg.speed * 1.2
        l = v.length()
        vcap = cfg.speed * (1.6 if (self.mission and self.mission['kind'] == 'formation_patrol') else 1.3)
        if l > vcap:
            v = v * (vcap / l)
        sep = self._separation()                                           # collision avoidance acts immediately (not low-passed)
        d.velocity = Vec3(d.velocity.x * 0.6 + v.x * 0.4 + sep.x * 0.6, d.velocity.y, d.velocity.z * 0.6 + v.z * 0.4 + sep.z * 0.6)

    def _refill_tick(self, dt):
        """Ground turnaround: a landed drone with an empty tank is refilled after cfg.refill_s and may bid for rows again."""
        sp = self.sprayer
        if sp is None or self.d.state != 'landed' or not sp.empty:
            self._refill_t = 0.0
            return
        self._refill_t = getattr(self, '_refill_t', 0.0) + dt
        if self._refill_t >= self.e.cfg.refill_s:
            sp.applied_l, self._refill_t = 0.0, 0.0
            sp.refills += 1
            self.e.log_event(self.d, f"TANK_REFILLED|{self.id}|n={sp.refills}")
            self.cb_force = True

    def _spray_tick(self, dt):
        """Valve control for the leg being flown: open only on a working leg AND when the drifted landing point is inside the field."""
        sp = self.sprayer
        if sp is None or not self.mission:
            return
        working = False
        me = (self.d.position.x, self.d.position.z)
        for tid in self.my:
            tk, r = self.tasks.get(tid), self.ts.get(tid)
            if tk is None or r is None or r['done'] or tk.kind == 'shadow':
                continue
            on, k = tk.meta.get('leg_on'), r['progress']
            tol = self.e.cfg.wp_tol
            for idx in (k - 1, k):                       # the leg being flown AND the one just finished (wp_tol turns early)
                if on and 1 <= idx < len(on) and on[idx]:
                    a, b = tk.waypoints[idx - 1], tk.waypoints[idx]
                    seg = math.hypot(b[0] - a[0], b[1] - a[1]) or 1e-6
                    ux, uz = (b[0] - a[0]) / seg, (b[1] - a[1]) / seg
                    s_ = (me[0] - a[0]) * ux + (me[1] - a[1]) * uz
                    xt = abs(-(me[0] - a[0]) * uz + (me[1] - a[1]) * ux)
                    if -tol - 0.5 <= s_ <= seg + tol + 0.5 and xt <= 2.0:
                        working = True
            break
        w = self.d.wind.get_force() if getattr(self.d, 'wind', None) is not None else None
        was = sp.valve
        sp.update((self.d.position.x, self.d.position.z), (self.d.velocity.x, self.d.velocity.z), (w.x, w.z) if w is not None else (0.0, 0.0),
                  working, self.mission['polygon'], dt, self.e.spray_cov)
        if sp.valve != was:
            self.e.log_event(self.d, f"SPRAY_{'ON' if sp.valve else 'OFF'}|{self.id}|tank={sp.remaining:.1f}L")

    def _track_line(self, tk, k, me):
        """Cross-track guidance for coverage legs ('strip' / 'segment'): steer at a carrot `look` metres ahead of the drone's
        projection on the leg A->B instead of pure-pursuing the end waypoint B. Pure pursuit lets a steady crosswind bow the
        track by roughly (wind/speed) x leg length (5-8 m on a 120 m row) and silently opens gaps between sweep rows;
        line tracking holds it to ~1 m. Far from the line (> 3 x look) or on the first leg: plain pursuit of B."""
        B = tk.waypoints[k]
        if k == 0 or tk.kind not in ('strip', 'segment'):
            return B
        A = tk.waypoints[k - 1]
        abx, abz = B[0] - A[0], B[1] - A[1]
        seg = math.hypot(abx, abz)
        if seg < 1e-6:
            return B
        ux, uz = abx / seg, abz / seg
        s = (me.x - A[0]) * ux + (me.z - A[1]) * uz              # along-track distance from A
        xt = -(me.x - A[0]) * uz + (me.z - A[1]) * ux            # signed cross-track error
        look = max(self.e.cfg.speed * 1.0, 2.0 * self.e.cfg.wp_tol)
        if abs(xt) > 3.0 * look:
            return B
        st = min(seg, max(s, 0.0) + look)
        return (A[0] + ux * st, A[1] + uz * st)

    def threat_active(self):
        return any(tid in self.threat_roles for tid in self.threat_est) and any(th['active'] for th in self.e.threats.values())

    def _separation(self):
        d, cfg = self.d, self.e.cfg
        push = Vec3(0, 0, 0)
        for o in self.e.neighbour_drones(d):
            dx, dz = d.position.x - o.position.x, d.position.z - o.position.z
            dist = math.hypot(dx, dz)
            if 1e-6 < dist < cfg.sep_radius:
                push = push + Vec3(dx / dist, 0, dz / dist) * cfg.speed * (cfg.sep_radius - dist) / cfg.sep_radius * 1.5
        return push

    def _formation_target(self, t):
        sp, cfg = self.mission, self.e.cfg
        members = [str(m) for m in sp.get('members', [])] or [self.id] + list(self.peers)
        alive = sorted((m for m in members if m == self.id or (m not in self.lost and m not in self.d.dag.revoked)),
                       key=lambda x: (len(x), x))
        rank = alive.index(self.id) if self.id in alive else 0
        lp, hd, _ = T.patrol_leader([tuple(p) for p in sp['path']], sp['speed'], max(0.0, t - sp['t0'] - sp.get('start_delay', 0.0)), loop=sp.get('loop', True))
        fwd, lat = T.formation_slot(sp.get('shape', 'v'), rank, len(alive), sp.get('spacing', cfg.formation_spacing))
        c, s = math.cos(hd), math.sin(hd)
        return (lp[0] + fwd * c - lat * s, lp[1] + fwd * s + lat * c)


class OpsEngine:
    def __init__(self, drones, cfg=None, profile='FULL', pct_per_s=None, seed=0, responder_slots=2):
        self.cfg = cfg or OpsConfig()
        self.drones = drones
        self.profile = profile
        self.t = 0.0
        self.by_id = {}
        self.agents = {}
        self.mesh = Mesh(self.cfg.comm_range, seed=seed)
        self.blackbox = Blackbox(self)
        self.workflow = None
        self.links = []
        self._idx = {}
        self._nb = {}
        self.rejects = {}
        self.events = []
        self.alerts = []
        self._mission_alert_start = 0
        from evidence import OperatorInbox
        self.operator_inbox = OperatorInbox()
        self.cloud = []
        self.threats = {}
        self.world_anomalies = []
        self.obstacles = ()
        self.swarm_mode = SwarmMode.COLLECTIVE
        self._anomaly_number = 0
        self.responder_slots = responder_slots
        self.ground_link_up = True
        self.hybrid_offline = False
        self.cut_gps_all = False
        self.online_mode = 'AUTO'
        self.uplink_up = True
        self.online = False
        self.gateway_id = None
        self.diag = 0.0
        self._pct = pct_per_s
        self.detector = lambda agent, anomaly: True
        self.spray_cov = None
        self.frame = None
        if self.cfg.home_latlon:
            import geo
            self.frame = geo.LocalFrame(*self.cfg.home_latlon)
        self.stats = {'rotations': 0, 'min_sep': 1e9, 'collisions': 0, 'evidence_delivered': 0}
        self.metrics = {'kill_t': {}, 'lost_detect': {}, 'claim_t': {}, 'threat_t0': {}, 'threat_confirm': {}, 'revoke_t': {}, 'hack_t': {}}
        self.nav_sup = NavModeSupervisor()
        self._sync_t = 0.0
        self._gossip_t = 0.0
        self.mission_id = None
        self.base_ledger_nodes = 0
        for d in drones:
            self.add_drone(d)

    # ------------------------------------------------------------------ plumbing
    def add_drone(self, d):
        self.by_id[str(d.id)] = d
        self.agents[str(d.id)] = Agent(self, d)

    def set_swarm_mode(self, mode):
        self.swarm_mode = SwarmMode(mode)
        for agent in self.agents.values():
            agent.perception.peer_samples.clear()
        self.mesh.q = deque(packet for packet in self.mesh.q if packet[2]['kind'] != 'PERCEPTION_SAMPLE')

    def clear_mission(self):
        """End the simulation sortie while retaining aircraft, ledgers, and evidence."""
        self.mission_id = None
        self.workflow = None
        self._mission_alert_start = len(self.alerts)
        self.world_anomalies.clear()
        self.threats.clear()
        self.obstacles = ()
        self.spray_cov = None
        self.diag = 0.0
        stale = {'MISSION', 'CBAA', 'HB', 'THREAT', 'PERCEPTION_SAMPLE', 'INSPECTION'}
        self.mesh.q = deque(packet for packet in self.mesh.q if packet[2]['kind'] not in stale)
        for agent in self.agents.values():
            agent.mission = agent.sprayer = None
            agent.tasks.clear()
            agent.ts.clear()
            agent.my.clear()
            agent.threat_est.clear()
            agent.threat_roles.clear()
            agent.perception = AgentPerception(agent)

    def pct_per_s(self, d):
        return self._pct(d) if self._pct else config.BATTERY_DRAIN_RATE

    def alive(self):
        return [d for d in self.drones if d.state != 'destroyed']

    def radio(self, agent, m):
        nb = self._nb.get(agent.id, ())
        if m['kind'] == EMERGENCY_BURST:
            if agent.d.compromised:
                return
            nb = [peer for peer in nb if self.blackbox.rf_link(agent.d, self.by_id[peer])]
        self.mesh.broadcast(agent.id, m, nb)

    def neighbour_drones(self, d):
        return [self.by_id[i] for i in self._nb.get(str(d.id), ()) if i in self.by_id and self.by_id[i].state == 'flying']

    def to_latlon(self, loc):
        """Local (x East, z North) metres -> (lat, lon) when cfg.home_latlon is set, else None."""
        return self.frame.to_latlon(loc[0], loc[1]) if self.frame else None

    def log_event(self, d, text):
        try:
            d.dag.add_event(text)
        except Exception:
            pass
        self.events.append((round(self.t, 2), str(d.id), text))

    def launch(self, d):
        if hasattr(d, 'reactivate'):
            d.reactivate()

    def mission_active(self, agent):
        return agent.mission is not None

    def push_cloud(self, report):
        if not self.hybrid_offline and not any(r['aid'] == report['aid'] for r in self.cloud):
            self.cloud.append(report)

    # metric hooks
    def note_lost(self, pid, by, t, why):
        self.metrics['lost_detect'].setdefault(pid, t)

    def note_claim(self, tid, by, t):
        self.metrics['claim_t'].setdefault((tid, self.agents[by].ts[tid]['epoch']), t)

    def note_threat_confirmed(self, tid, by, t):
        self.metrics['threat_confirm'].setdefault(tid, t)

    # ------------------------------------------------------------------ operator / world actions
    @property
    def ground_link_available(self):
        return self.ground_link_up and not self.hybrid_offline

    def can_reach_ground(self, drone):
        p, base = drone.position, self.cfg.base
        return (self.ground_link_available and drone.state != 'destroyed' and not drone.compromised
                and math.hypot(p.x - base[0], p.z - base[1]) <= self.cfg.ground_range)

    def operator_send(self, kind, body, *, onboard=False):
        """Send an operator message, optionally loading it locally into simulated aircraft."""
        if not onboard and not self.ground_link_available:
            self.events.append((round(self.t, 2), 'OPERATOR', f"{kind} NOT DELIVERED (ground link jammed)"))
            return False
        base = self.cfg.base
        m = make_msg(None, kind, body, ttl=8, operator=True)
        for d in self.alive():
            if onboard or math.hypot(d.position.x - base[0], d.position.z - base[1]) <= self.cfg.ground_range:
                self.agents[str(d.id)].on_message(dict(m))
        return True

    def upload_mission(self, spec, *, onboard=False, workflow_factory=None):
        spec = dict(spec)
        if not onboard and not self.ground_link_available:
            return self.operator_send('MISSION', spec)
        spec.setdefault('id', f"M{random.getrandbits(24):x}")
        spec.setdefault('t0', self.t)
        if spec['kind'] == 'formation_patrol':
            spec.setdefault('members', [str(d.id) for d in self.alive() if d.state != 'landed'])
        self.mission_id = spec['id']
        self.workflow = workflow_factory(self, spec) if workflow_factory else None
        xs = []
        if 'rect' in spec:
            x0, z0, x1, z1 = spec['rect']
            self.diag = math.hypot(x1 - x0, z1 - z0)
        elif 'polyline' in spec:
            self.diag = T.polyline_length([tuple(p) for p in spec['polyline']])
        return self.operator_send('MISSION', spec, onboard=onboard)

    def inject_forged(self, victim_id, kind='CBAA'):
        """Attacker without keys injects a message pretending to be someone: rejected at the door."""
        a = self.agents[str(victim_id)]
        fake = {'id': f"FORGED:{random.getrandbits(32):x}", 'kind': kind, 'src': str(victim_id),
                'body': {'ts': {}}, 'ttl': 0, 'mac': 'deadbeef' * 8, 'sig': b'\x00' * 64}
        a.on_message(fake)
        # attacker that even knows group MAC key but not the Ed25519 key: unsigned/bad-signature
        from ops.mesh import _canon
        import hmac as _h
        from config import HOP_KEY
        payload = _canon(kind, str(victim_id), {'ts': {}})
        fake2 = {'id': f"FORGED:{random.getrandbits(32):x}", 'kind': kind, 'src': str(victim_id), 'body': {'ts': {}}, 'ttl': 0,
                 'mac': _h.new(HOP_KEY, payload, 'sha256').hexdigest(), 'sig': b'\x01' * 64}
        a.on_message(fake2)

    def spawn_threat(self, pos, vel=(0.0, 0.0), tid='T1'):
        self.threats[tid] = {'id': tid, 'pos': list(pos), 'vel': list(vel), 'active': True}
        self.metrics['threat_t0'][tid] = self.t

    def clear_threat(self, tid):
        """World threat gone. Agents notice by report timeout (5 s) and release roles themselves."""
        self.threats.pop(tid, None)

    def spawn_anomaly(self, pos, kind='intruder', *, sensor_readings=None):
        self._anomaly_number += 1
        aid = f"A{self._anomaly_number}"
        anomaly = {'id': aid, 'pos': list(pos), 'kind': kind}
        if sensor_readings is not None:
            anomaly['sensor_readings'] = dict(sensor_readings)
        self.world_anomalies.append(anomaly)
        return aid

    def remove_anomaly(self, aid):
        self.world_anomalies[:] = [anomaly for anomaly in self.world_anomalies if anomaly['id'] != aid]

    def kill(self, did, sync_first=True):
        d = self.by_id.get(str(did))
        if d is None or d.state == 'destroyed':
            return
        if sync_first:                                             # survivability: force-sync ledger to nearest survivor
            others = [o for o in self.alive() if o is not d]
            if others:
                n = min(others, key=lambda o: (o.position - d.position).length())
                d.dag.add_event(f"DRONE_LOST_NOTICE|{d.id}")
                sync_dags_hardened(d, n)
        self.metrics['kill_t'][str(did)] = self.t
        d.state = 'destroyed'
        d.velocity = Vec3(0, 0, 0)

    def hack(self, did, offset=(60.0, 0.0)):
        """Captured drone: keeps VALID keys but lies (false position, invented threats)."""
        a = self.agents[str(did)]
        a.captured = {'dx': offset[0], 'dz': offset[1]}
        self.metrics['hack_t'][str(did)] = self.t

    def cut_ground_link(self, cut=True):
        self.ground_link_up = not cut

    def cut_gps(self, cut=True):
        self.cut_gps_all = cut
        for d in self.alive():
            d.gnss_denied = cut

    # ------------------------------------------------------------------ step
    def _compute_links(self):
        al = [d for d in self.alive()]
        self._alive_list = al
        n = len(al)
        self._idx = {str(d.id): i for i, d in enumerate(al)}
        self._nb = {str(d.id): [] for d in al}
        self.links = []
        if n < 2:
            return
        P = np.array([[d.position.x, d.position.z, d.position.y] for d in al])
        D = np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1])      # horizontal (radio/comms)
        D3 = np.sqrt((P[:, None, :] - P[None, :, :]) ** 2).sum(axis=2) if False else np.sqrt(((P[:, None, :] - P[None, :, :]) ** 2).sum(axis=2))
        ii, jj = np.where(np.triu(D < self.cfg.comm_range, 1))
        ids = [str(d.id) for d in al]
        for i, j in zip(ii.tolist(), jj.tolist()):
            self._nb[ids[i]].append(ids[j])
            self._nb[ids[j]].append(ids[i])
            self.links.append((i, j))
        # separation metric (airborne only)
        fl = [k for k, d in enumerate(al) if d.state == 'flying']
        if len(fl) > 1:
            Df = D3[np.ix_(fl, fl)] + np.eye(len(fl)) * 1e9              # 3-D separation (altitude layers count)
            m = float(Df.min())
            self.stats['min_sep'] = min(self.stats['min_sep'], m)
            if m < 1.0:
                self.stats['collisions'] += 1
                self.stats.setdefault('collision_t', []).append(round(self.t, 1))

    def step(self, dt, *, transit=False, returning=False):
        """PRE-move: messaging + decisions (sets drone.velocity). Caller then moves drones + updates navigation."""
        for th in self.threats.values():
            th['pos'][0] += th['vel'][0] * dt
            th['pos'][1] += th['vel'][1] * dt
        self._tick_mesh(dt, idle=False)
        t = self.t
        for d in self.alive():
            if not self.blackbox.controls(d):
                self.agents[str(d.id)].tick(dt, t, transit=transit, returning=returning)
        if self.workflow is not None:
            self.workflow.tick(returning=returning)
        self._update_online()

    def step_idle(self, dt):
        """Maintain emergency communications when the operator flies manually."""
        self._tick_mesh(dt, idle=True)

    def _tick_mesh(self, dt, *, idle):
        previous = self.t
        self.t += dt
        t = self.t
        self._compute_links()
        kinds = {EMERGENCY_BURST} if idle else None
        for _, dst, m in self.mesh.due(t, kinds=kinds):
            a = self.agents.get(dst)
            if a is not None and a.d.state != 'destroyed':
                a.on_message(dict(m))
        self.blackbox.tick(previous, t)

    def _update_online(self):
        want = self.online_mode == 'ONLINE' or (self.online_mode == 'AUTO' and self.uplink_up)
        if self.online_mode == 'OFFLINE' or self.hybrid_offline:
            want = False
        gws = [a for a in self.agents.values() if a.is_gateway and a.d.state == 'flying']
        self.gateway_id = gws[0].id if gws and want else None
        self.online = bool(want and self.gateway_id is not None)
        if self.online:
            seen, stack = {self.gateway_id}, [self.gateway_id]
            while stack:
                for nb in self._nb.get(stack.pop(), ()):
                    if nb not in seen:
                        seen.add(nb)
                        stack.append(nb)
            for d in self.alive():
                d.internet_ok = str(d.id) in seen
            for gw in gws[:1]:
                for r in gw.d.mission_data.get('reports', []):
                    self.push_cloud(r)
        else:
            for d in self.alive():
                d.internet_ok = False

    def post(self, dt):
        """POST-move: nav-mode supervision, ledger sync, trust gossip, RTH base sync, captured/revoked handling."""
        self.nav_sup.update(self.alive(), self.t)
        self._sync_t += dt
        self._gossip_t += dt
        if self._sync_t >= self.cfg.sync_period:
            self._sync_t = 0.0
            al = self.alive()
            for d in al:
                nbs = self._nb.get(str(d.id), [])
                for nb in random.sample(nbs, min(2, len(nbs))):
                    sync_dags_hardened(d, self.by_id[nb])
        if self._gossip_t >= self.cfg.gossip_period:
            self._gossip_t = 0.0
            for i, j in self.links:
                a, b = self._alive_list[i], self._alive_list[j]
                gossip(self.agents[str(a.id)].trust, self.agents[str(b.id)].trust)
            for a in self.agents.values():
                for tgt in a.d.dag.revoked:
                    if tgt in self.by_id and not self.by_id[tgt].compromised:
                        self.by_id[tgt].compromised = True
                        self.metrics['revoke_t'].setdefault(tgt, self.t)
                        self.log_event(a.d, f"KEY_REVOKED|{tgt}|t={self.t:.1f}")
        for d in self.alive():                                     # landed at base => data sync into base ledger
            if d.state == 'landed' and not getattr(d, '_synced_landing', False) and d.dag.size() > 1:
                d._synced_landing = True
                self.base_ledger_nodes = max(self.base_ledger_nodes, d.dag.size())
                self.log_event(d, f"RTH_SYNC|{d.id}|nodes={d.dag.size()}|reports={len(d.mission_data.get('reports', []))}")
                for r in d.mission_data.get('reports', []):
                    self.push_cloud(r)
            if d.state in ('flying', 'takeoff'):
                d._synced_landing = False

    # ------------------------------------------------------------------ status / HUD
    def tasks_progress(self):
        """(done, total) over coverage tasks in the most-informed agent's view."""
        if self.workflow is not None:
            return self.workflow.progress()
        best = (0, 0)
        for a in self.agents.values():
            tot = [k for k, tk in a.tasks.items() if tk.kind != 'shadow']
            done = sum(1 for k in tot if a.ts[k]['done'])
            if done >= best[0] and len(tot) >= best[1]:
                best = (done, len(tot))
        return best

    def ledger_status(self):
        al = [d for d in self.alive() if not d.compromised] or self.alive()
        if not al:
            return 'NO-DRONES', 0
        big = max(al, key=lambda d: d.dag.size())
        return ('VERIFIED (SHA-256+Ed25519)' if big.dag.validate_full_dag() else 'TAMPERED'), big.dag.size()

    def hud(self, profile_label=None, alt=None):
        al = self.alive()
        fly = [d for d in al if d.state == 'flying']
        modes = {'FULL': 0, 'DEGRADED': 0, 'DENIED': 0}
        for d in al:
            modes[getattr(d, 'nav_mode', 'DEGRADED')] = modes.get(getattr(d, 'nav_mode', 'DEGRADED'), 0) + 1
        gps_off = self.cut_gps_all or self.hybrid_offline
        gps_status = 'OFF (Jammed)' if self.cut_gps_all else ('OFF (Onboard navigation)' if self.hybrid_offline else 'ON')
        nav_src = 'VIO + UWB Ranging' if gps_off else ('GPS+RTK' if modes['FULL'] else 'GPS')
        alt_txt = f"{alt:.0f}m AGL" if alt is not None else (f"{sum(d.position.y for d in fly) / len(fly):.0f}m AGL" if fly else '-')
        led, nodes = self.ledger_status()
        dn, tot = self.tasks_progress()
        link = 'JAMMED' if not self.ground_link_up else ('OFFLINE' if self.hybrid_offline else 'ACTIVE')
        lines = [
            f"Profile: {profile_label or self.profile} | Alt: {alt_txt} | Airborne {len(fly)}/{len(al)}",
            f"Ground Link: {link} | Mesh Link: ACTIVE (FHSS) | links {len(self.links)}",
            f"GPS: {gps_status} | Nav: {nav_src} | {self.nav_sup.hud_line(modes)}",
            f"Mode: {'ONLINE via Gateway D' + str(self.gateway_id) if self.online else 'OFFLINE (P2P mesh only)'} [{self.online_mode}]",
            f"Tasks {dn}/{tot} | DAG Ledger: {nodes} nodes | Consensus: {led}",
        ]
        if self.threats:
            ts = ', '.join(sorted(self.threats))
            roles = sorted({k for a in self.agents.values() for k in a.my if k.startswith('shadow')})
            lines.append(f"THREAT {ts} | roles: {len(roles)} tracking")
        if len(self.alerts) > self._mission_alert_start:
            t, txt, by = self.alerts[-1]
            if self.t - t < 6:
                lines.append(f"!! {txt}")
        if self.rejects:
            lines.append("Rejected fake msgs: " + ', '.join(f"{k}={v}" for k, v in sorted(self.rejects.items())))
        return lines

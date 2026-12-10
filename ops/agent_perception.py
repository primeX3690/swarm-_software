"""Per-drone sensing, inspection, and progress-preserving coverage handoff."""

import math
from dataclasses import dataclass

from perception_plugin import SectorPerceptionEngine, SwarmMode, load_sector_model


INSPECT_SECONDS = 1.2
STATUS_SECONDS = 4.0
TELEMETRY_PERIOD = 0.5
CONFIRM_CONFIDENCE = 0.88


@dataclass(frozen=True)
class Inspection:
    aid: str
    label: str
    sensor: str
    until: float
    tasks: tuple


class AgentPerception:
    def __init__(self, agent, plugin_id=None):
        self.agent = agent
        self.sensor = (load_sector_model(plugin_id, profile=agent.e.profile)
                       if plugin_id else SectorPerceptionEngine())
        self.snapshot = None
        self.inspection = None
        self.result = None
        self.peer_inspections = {}
        self.peer_samples = {}
        self.confirmed = set()
        self._last_sample = -math.inf
        self._last_transmit = -math.inf

    @property
    def mission_id(self):
        return self.agent.mission['id'] if self.agent.mission else None

    def sample(self, t, *, share):
        a = self.agent
        if self.snapshot is not None and t - self._last_sample < 0.2:
            return
        d = a.d
        self.snapshot = self.sensor.sense(
            (d.position.x, d.position.y, d.position.z), t, a.e.obstacles,
            getattr(d, 'optical_flow_velocity', None), depth_range=2.0 * a.e.cfg.sep_radius,
        )
        if (share and self.sensor.rules and a.e.swarm_mode == SwarmMode.COLLECTIVE
                and t - self._last_transmit >= TELEMETRY_PERIOD and a.e._nb.get(a.id)):
            a.send('PERCEPTION_SAMPLE', {'mission': self.mission_id, **self.snapshot.telemetry()})
            self._last_transmit = t
        self._last_sample = t

    def receive(self, kind, src, body, t):
        a = self.agent
        if not self.sensor.rules or src == 'OPERATOR' or body.get('mission') != self.mission_id:
            return
        if kind == 'PERCEPTION_SAMPLE':
            velocity = body.get('vio')
            if (a.e.swarm_mode == SwarmMode.COLLECTIVE and isinstance(velocity, list)
                    and len(velocity) == 2 and all(isinstance(v, (float, int)) and math.isfinite(v) for v in velocity)):
                self.peer_samples[src] = (t, tuple(velocity))
        else:
            label, aid, ids = body.get('label'), body.get('aid'), body.get('tasks', [])
            if (label not in {label for label, _, priority in self.sensor.rules.values() if priority}
                    or not isinstance(aid, str) or not isinstance(ids, list)
                    or not all(isinstance(tid, str) and tid in a.ts for tid in ids)):
                return
            self.peer_inspections[src] = Inspection(aid, label, '', t + STATUS_SECONDS, tuple(ids))

    def can_inspect(self, t):
        a = self.agent
        return (a.d.battery > a.e.cfg.swap_pct and not a.threat_active()
                and getattr(a.d, 'vehicle_profile', 'QUADCOPTER') == 'QUADCOPTER'
                and (self.inspection is None or self.inspection.until <= t))

    def start(self, aid, observation, t):
        a = self.agent
        me = a.d.position
        # Flight status comes from heartbeats. Collective mode also checks whether
        # the fresh peer VIO vector puts that neighbor beyond radio range soon.
        eligible = False
        for pid in a.e._nb.get(a.id, ()):
            peer = a.peers.get(pid)
            peer_inspection = self.peer_inspections.get(pid)
            if (not peer or pid in a.lost or pid in a.d.dag.revoked or peer['s'] != 'flying'
                    or t - peer['t'] > 1.0 or peer['b'] <= a.e.cfg.swap_pct
                    or (peer_inspection and t < peer_inspection.until)):
                continue
            observed_at, velocity = self.peer_samples.get(pid, (-math.inf, (0.0, 0.0)))
            if a.e.swarm_mode == SwarmMode.COLLECTIVE and t - observed_at < 1.0:
                px, pz = peer['p']
                if math.hypot(px + velocity[0] * INSPECT_SECONDS - me.x,
                              pz + velocity[1] * INSPECT_SECONDS - me.z) >= a.e.cfg.comm_range:
                    continue
            eligible = True
            break
        released = tuple(tid for tid in a.my if eligible and a.tasks[tid].priority == 0 and not a.ts[tid]['done'])
        for tid in released:
            a._release(tid)
        self.inspection = Inspection(aid, observation.label, observation.sensor, t + INSPECT_SECONDS, released)
        a.send('INSPECTION', {'mission': self.mission_id, 'aid': aid, 'label': observation.label,
                              'tasks': list(released)})

    def active(self, t):
        return self.inspection is not None and t < self.inspection.until

    def being_inspected(self, aid, t):
        simultaneous = self.inspection is not None and self.inspection.aid == aid
        return any(item.aid == aid and t < item.until and pid not in self.agent.d.dag.revoked
                   and (not simultaneous or pid < self.agent.id)
                   for pid, item in self.peer_inspections.items())

    def finish(self, t, observation=None):
        item, self.inspection = self.inspection, None
        if item is not None:
            text = f'Verified {item.label}' if observation else f'Resuming scan after {item.label}'
            self.result = (t + STATUS_SECONDS, text, item.tasks)

    def note_detection(self, label, loc, t):
        if not self.active(t) and (not self.result or self.result[0] <= t):
            self.result = (t + STATUS_SECONDS, f'Detected {label} at {loc}', ())

    def note_diagnostic(self, observation, t):
        self.result = (t + STATUS_SECONDS, f'{observation.sensor}: {observation.label}', ())

    def status(self, t):
        a = self.agent
        if a.d.state != 'flying':
            return 0, ''
        if self.active(t):
            item = self.inspection
            return 3, self._with_handoff(f'{item.sensor}: Inspecting {item.label}', item.tasks)
        if self.result and t < self.result[0]:
            _, text, tasks = self.result
            return 2, self._with_handoff(text, tasks)
        for item in self.peer_inspections.values():
            if t < item.until and any(tid in a.my for tid in item.tasks):
                return 1, f'Covering inspection handoff for {item.label}'
        if self.snapshot and self.snapshot.nearest_depth is not None:
            return 1, f'LiDAR: obstacle {self.snapshot.nearest_depth:.1f} m'
        return 0, ''

    def _with_handoff(self, text, task_ids):
        a = self.agent
        owners = sorted({a.ts[tid]['z'] for tid in task_ids if a.ts[tid]['z'] not in (None, a.id)})
        if owners:
            return f'{text} | Grid handed off to D{", D".join(owners)}'
        if any(a.ts[tid]['z'] is None for tid in task_ids):
            return f'{text} | Grid handoff pending'
        return text

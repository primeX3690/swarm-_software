"""Simulation flight phases and sector formation presets around the Ops planner."""

import math
from dataclasses import dataclass

from ursina import Vec3

from navigation import nav_pos
from ops import tasks


@dataclass(frozen=True)
class Formation:
    name: str
    pattern: str


LINEAR = (Formation("Linear Single-File Convoy", 'trail'), Formation("Multi-Line Parallel Track Patrol", 'tracks'))
FIELD = (Formation("Lawn-Mower Scan Grid", 'grid'), Formation("Adaptive Field-Boundary Spread", 'spread'))
SEARCH = (Formation("Dispersed Expanding Search", 'expand'), Formation("Sequential Follow-the-Leader Trail", 'trail'))
MAPPING = (Formation("3D Parallel Terrain Swath Grid", 'tracks'), Formation("Perimeter Loop Patrol", 'loop'))
RECON = (
    Formation("Aerodynamic V-Shape", 'v'),
    Formation("Border Perimeter Linear Patrol", 'edge'),
    Formation("Overwatch Surveillance Grid", 'grid'),
)


def formations_for(spec):
    if spec is None:
        return ()
    if spec.group == 'defence':
        return RECON
    if spec.sector in ('railway', 'utilities', 'pipeline', 'gas_inspection', 'delivery'):
        return LINEAR
    if spec.sector == 'agri':
        return FIELD
    if spec.sector in ('rescue', 'government'):
        return SEARCH
    if spec.sector in ('mining', 'building_inspection', 'corporate', 'security'):
        return MAPPING
    return FIELD


def mission_geometry(half):
    rect = (-half, -half, half, half)
    loop = ((-half, -half), (half, -half), (half, half), (-half, half), (-half, -half))
    line = ((-half, -half * 0.45), (0, half * 0.45), (half, -half * 0.45))
    return rect, loop, line


def parallel_track_route(line, offset):
    """Join three adjacent passes for the existing corridor partitioner."""
    tracks = []
    for lane in (-offset, 0.0, offset):
        tracks.append(tuple((x, z + lane) for x, z in line))
    return tracks[0] + tracks[1][::-1] + tracks[2]


class MissionLifecycle:
    """Observe mission progress and supply temporary formation commands before task execution."""

    def __init__(self):
        self.phase = 'Ready'
        self.formation = None
        self.engine = None
        self.mission = None
        self.progress = 0.0
        self._transit_time = 0.0
        self._work_start = 0.0

    @property
    def staging(self):
        return self.phase in ('Takeoff', 'Formation Transit')

    def start(self, engine, mission, formation, half):
        self.engine, self.mission, self.formation = engine, mission, formation
        self.half = half
        self.phase = 'Takeoff'
        self.progress = self._transit_time = 0.0

    def finish_manually(self, returning=False):
        if self.mission is not None:
            self.phase = 'Operator Return' if returning else 'Manual Flight'

    def pre(self, dt, drones, launch_pending):
        flyers = sorted((d for d in drones if d.state == 'flying'), key=lambda d: d.id)
        if not drones:
            self.phase = 'Mission Interrupted'
            return flyers
        if not flyers and not launch_pending and all(d.state == 'landed' for d in drones):
            self._launch_recharged(drones)
        if self.phase == 'Takeoff' and flyers and not launch_pending and not any(
            d.state in ('grounded', 'takeoff') for d in drones
        ):
            self.phase = 'Formation Transit'
        if self.phase == 'Formation Transit':
            self._transit_time += dt
        return flyers

    def _slots(self, count):
        pattern = self.formation.pattern
        half = self.half
        _, loop, line = mission_geometry(half * 0.78)
        seconds = max(0.0, self._transit_time - 5.0)
        if pattern in ('trail', 'edge', 'loop'):
            path = loop if pattern == 'loop' else line
            if pattern == 'edge':
                path = loop[:3]
            elif pattern == 'trail':
                path = self.mission.get('polyline') or self.mission.get('path') or (
                    (-half * 0.78, 0), (0, 0), (half * 0.70, half * 0.40),
                )
            length = tasks.polyline_length(path)
            if pattern == 'loop':
                return [tasks.point_along(path, (length * i / count + seconds * 1.6) % length) for i in range(count)]
            spacing = min(2.6, length / (count + 2))
            head = min(length, (count - 1) * spacing + seconds * 1.6)
            return [tasks.point_along(path, head - i * spacing) for i in range(count)]
        if pattern == 'v':
            spacing = min(2.6, half / max(1, count // 2))
            return [tasks.formation_slot('v', i, count, spacing) for i in range(count)]
        if pattern == 'expand':
            radius = half * min(0.72, 0.28 + self._transit_time * 0.035)
            return [(radius * math.cos(math.tau * i / count), radius * math.sin(math.tau * i / count))
                    for i in range(count)]
        x0, z0, x1, z1 = self.mission.get('rect', (-half, -half, half, half))
        width, depth = (x1 - x0), (z1 - z0)
        if pattern == 'tracks':
            cols = min(3, count)
        else:
            cols = min(count, math.ceil(math.sqrt(count * width / depth)))
        rows = math.ceil(count / cols)
        trim = 0.82 if pattern == 'spread' else 0.65
        cx, cz = (x0 + x1) / 2, (z0 + z1) / 2
        return [(cx + trim * width * ((i % cols + 0.5) / cols - 0.5),
                 cz + trim * depth * ((i // cols + 0.5) / rows - 0.5))
                for i in range(count)]

    def transit_commands(self, flyers, dt):
        if self.phase == 'Takeoff':
            return {d.id: Vec3(0, d.velocity.y, 0) for d in flyers}
        if self.phase != 'Formation Transit' or not flyers:
            return {}

        commands, distances = {}, []
        for drone, (x, z) in zip(flyers, self._slots(len(flyers))):
            pos = nav_pos(drone)
            delta = Vec3(x - pos.x, 0, z - pos.z)
            distance = delta.length()
            distances.append(distance)
            if self.engine.agents[str(drone.id)].threat_active():
                continue
            speed = min(self.engine.cfg.speed, distance / max(0.9, dt))
            vx, vz = (delta.x * speed / distance, delta.z * speed / distance) if distance else (0, 0)
            commands[drone.id] = Vec3(vx, drone.velocity.y, vz)
        min_time = 12.0 if self.formation.pattern in ('trail', 'edge', 'loop', 'expand') else 3.0
        if self._transit_time >= 26 or (self._transit_time >= min_time and max(distances) < 1.5):
            self.phase = 'Autonomous Patrol'
            self._work_start = self.engine.t
            for agent in self.engine.agents.values():
                if agent.mission and agent.mission['id'] == self.engine.mission_id:
                    agent.mission['t0'] = self._work_start
        return commands

    def post(self, drones):
        if self.phase in ('Auto RTL', 'Operator Return'):
            if self.phase == 'Auto RTL':
                self._return_flyers(drones)
            if not any(d.state in ('takeoff', 'flying', 'rth', 'landing') for d in drones):
                self.phase = 'Landed'
            return
        if self.phase != 'Autonomous Patrol':
            return
        if not drones:
            self.phase = 'Mission Interrupted'
            return
        engine = self.engine
        if engine.workflow is not None:
            done, expected = engine.workflow.progress()
            self.progress = done / expected if expected else 0.0
            if done == expected:
                self.phase = 'Auto RTL'
                self._return_flyers(drones)
            elif not any(d.state in ('grounded', 'takeoff', 'flying', 'rth', 'landing') for d in drones):
                if not engine.workflow.needs_service():
                    self.phase = 'Mission Interrupted'
            return
        if self.mission['kind'] == 'formation_patrol':
            duration = tasks.polyline_length(self.mission['path']) / self.mission['speed']
            elapsed = engine.t - self._work_start - self.mission.get('start_delay', 0.0)
            self.progress = min(1.0, max(0.0, elapsed) / max(duration, 1e-6))
            if self.progress == 1 and not self._patrol_formation_arrived(drones):
                self.progress = 0.99
        else:
            current = [a for a in engine.agents.values() if a.mission and a.mission['id'] == engine.mission_id]
            expected = {tid for a in current for tid, task in a.tasks.items() if task.kind != 'shadow'}
            done = {tid for a in current for tid in expected & a.ts.keys() if a.ts[tid]['done']}
            if expected:
                self.progress = len(done) / len(expected)
        if self.progress == 1 and not any(a.threat_active() for a in engine.agents.values()):
            self.phase = 'Auto RTL'
            self._return_flyers(drones)
        elif all(d.state == 'landed' for d in drones):
            self._launch_recharged(drones)

    def _launch_recharged(self, drones):
        available = [d for d in drones if d.battery >= self.engine.cfg.reserve_min_pct]
        if available:
            self.engine.launch(max(available, key=lambda d: d.battery))

    def _patrol_formation_arrived(self, drones):
        flyers = [d for d in drones if d.state == 'flying']
        if not flyers:
            return False
        tolerance = max(1.5, self.engine.cfg.wp_tol * 2)
        for drone in flyers:
            agent = self.engine.agents[str(drone.id)]
            x, z = agent._formation_target(self.engine.t)
            position = nav_pos(drone)
            if math.hypot(position.x - x, position.z - z) > tolerance:
                return False
        return True

    def _return_flyers(self, drones):
        for drone in drones:
            if drone.state == 'flying':
                drone.start_rth()

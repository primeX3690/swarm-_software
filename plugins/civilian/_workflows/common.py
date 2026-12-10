"""Shared navigation and sortie state for civilian workflows."""

import math
from dataclasses import dataclass

from ursina import Vec3

from navigation import nav_pos
from ops.agent_perception import CONFIRM_CONFIDENCE


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    z: float
    action: str = ''
    name: str = ''


@dataclass
class Sortie:
    route: list
    cursor: int = 0
    dwell: float = 0.0
    service_started: float | None = None
    servicing: bool = False
    tank_pct: float = 100.0
    returning: bool = False
    spot: tuple | None = None


def _at(point, height, action='', name=''):
    return Waypoint(point[0], height, point[1], action, name)


def _bounds(mission):
    if 'rect' in mission:
        return tuple(mission['rect'])
    xs, zs = zip(*mission['polyline'])
    return min(xs), min(zs), max(xs), max(zs)


def _cells(rect, swath, count):
    x0, z0, x1, z1 = rect
    nx = max(count, math.ceil((x1 - x0) / swath))
    nz = max(1, math.ceil((z1 - z0) / swath))
    dx, dz = (x1 - x0) / nx, (z1 - z0) / nz
    for i in range(count):
        domain = []
        for col in range(i * nx // count, (i + 1) * nx // count):
            rows = range(nz) if col % 2 == 0 else reversed(range(nz))
            for row in rows:
                domain.append((f'{col}:{row}', (x0 + (col + 0.5) * dx, z0 + (row + 0.5) * dz)))
        yield domain


class CivilianWorkflow:
    def __init__(self, engine, mission):
        self.engine, self.mission = engine, mission
        self.members = [engine.by_id[i] for i in mission['members']]
        self.sorties = {}
        self.started = None
        self.status = ''
        self.confirmed = set()

    def handles(self, agent):
        return (agent.id in self.sorties and agent.mission is not None
                and agent.mission['id'] == self.mission['id'])

    def paths(self):
        return tuple(tuple((wp.x, wp.y, wp.z) for wp in sortie.route) for sortie in self.sorties.values())

    def progress(self):
        return (sum(s.cursor for s in self.sorties.values()), sum(len(s.route) for s in self.sorties.values()))

    def observe_candidates(self, agent, kinds=None):
        p = agent.d.position
        reach = agent._detect_radius()
        for item in self.engine.world_anomalies:
            if item['id'] in self.confirmed or (kinds is not None and item['kind'] not in kinds):
                continue
            x, z = item['pos']
            offset = (x - p.x, z - p.z)
            if math.hypot(*offset) > reach or not self.engine.detector(agent, item):
                continue
            observed = agent.perception.sensor.observe(item['kind'], offset, reach, item.get('sensor_readings'))
            if observed is not None and observed.confidence >= CONFIRM_CONFIDENCE:
                yield item, observed

    def report(self, agent, item, observation, **details):
        if item['id'] in self.confirmed:
            return
        self.confirmed.add(item['id'])
        agent._report_anomaly(self.engine.t, item['id'], item['kind'], observation.offset,
                              observation, exact_loc=tuple(item['pos']), details=details)

    def scan(self, agent):
        for item, observation in self.observe_candidates(agent):
            self.report(agent, item, observation)

    def navigate(self, agent, wp, speed=None, *, precise=False):
        d = agent.d
        # VIO feeds ordinary guidance. A simulated nadir camera supplies local alignment for spot work.
        p = d.position if precise else nav_pos(d)
        delta = Vec3(wp.x - p.x, 0, wp.z - p.z)
        distance = delta.length()
        cap = self.engine.cfg.speed if speed is None else speed
        velocity = delta.normalized() * min(cap, distance * (0.9 if precise else 1.6))
        avoid = agent._separation()
        d.target_flight_height = wp.y
        d.velocity = Vec3(velocity.x + avoid.x, d.velocity.y, velocity.z + avoid.z)
        tol = min(self.engine.cfg.wp_tol, 0.45) if precise else self.engine.cfg.wp_tol
        return distance <= tol and abs(d.position.y - wp.y) <= 0.55

    def tick(self, *, returning=False):
        if returning:
            return
        for member in self.members:
            agent = self.engine.agents[str(member.id)]
            if self.handles(agent) and not self.engine.blackbox.controls(member):
                self.service(agent, self.sorties[agent.id])

    def service(self, agent, sortie):
        d = agent.d
        if d.state == 'landed' and sortie.cursor < len(sortie.route) and d.battery >= 85.0:
            d.reactivate()

    def needs_service(self):
        return any(self.engine.by_id[node].state == 'landed' and sortie.cursor < len(sortie.route)
                   for node, sortie in self.sorties.items())

    def receive_assist(self, agent, source, body):
        pass

    def receive_report(self, agent, body):
        pass

    def fly(self, agent, dt):
        if self.started is None:
            self.started = self.engine.t
        sortie = self.sorties[agent.id]
        if sortie.cursor >= len(sortie.route):
            if not sortie.returning:
                self.engine.log_event(agent.d, f'RTH|{agent.id}|sortie-complete')
                agent.d.start_rth()
                sortie.returning = True
            return
        self.advance(agent, sortie, dt)

    def advance(self, agent, sortie, dt):
        self.scan(agent)
        if self.navigate(agent, sortie.route[sortie.cursor]):
            sortie.cursor += 1

    def event(self, agent, event, status):
        self.status = status
        self.engine.log_event(agent.d, event)

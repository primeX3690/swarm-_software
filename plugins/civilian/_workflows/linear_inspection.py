"""Civilian linear asset inspection."""

import math

from ursina import Vec3

from ops import tasks

from .common import CivilianWorkflow, Sortie, Waypoint, _at


class LinearInspection(CivilianWorkflow):
    def __init__(self, engine, mission):
        super().__init__(engine, mission)
        self.path = [tuple(p) for p in mission['polyline']]
        self.length = tasks.polyline_length(self.path)
        self.inspection = None
        self.order = {}
        self.status = 'Linear asset patrol'
        for i, drone in enumerate(self.members):
            self.order[str(drone.id)] = i
            stride = max(engine.cfg.formation_spacing, engine.cfg.wp_tol * 2)
            n = max(1, math.ceil(self.length / stride))
            self.sorties[str(drone.id)] = Sortie([
                _at(tasks.point_along(self.path, self.length * j / n), drone.target_flight_height)
                for j in range(n + 1)
            ])

    def advance(self, agent, sortie, dt):
        d, t = agent.d, self.engine.t
        wp = sortie.route[sortie.cursor]
        order = self.order[agent.id]
        if sortie.cursor == 0 and t - self.started < order * 1.05:
            d.velocity = Vec3(0, d.velocity.y, 0)
            return
        if self.inspection is not None:
            owner, item, observation, started = self.inspection
            if self.engine.by_id[owner].state != 'flying' or t - started > 10.0:
                self.inspection = None
            elif owner == agent.id:
                target = _at(item['pos'], wp.y)
                if self.navigate(agent, target, speed=1.4, precise=True):
                    sortie.dwell += dt
                    if sortie.dwell >= 0.8:
                        self.report(agent, item, observation, capture_mode='close-up', resolution=[3840, 2160])
                        self.event(agent, f'CLOSE_UP_CAPTURE|{item["id"]}', f'D{d.id} captured a close-up of {observation.label}')
                        self.inspection, sortie.dwell = None, 0.0
                return
            else:
                # Shift just the active waypoint and continue advancing along track.
                if math.dist((wp.x, wp.z), item['pos']) <= max(2.4, self.engine.cfg.sep_radius * 1.8):
                    previous = sortie.route[max(0, sortie.cursor - 1)]
                    following = sortie.route[min(len(sortie.route) - 1, sortie.cursor + 1)]
                    dx, dz = following.x - previous.x, following.z - previous.z
                    scale = max(2.6, self.engine.cfg.sep_radius * 1.6) / (math.hypot(dx, dz) or 1)
                    wp = Waypoint(wp.x - dz * scale, wp.y, wp.z + dx * scale)
        if self.inspection is None:
            candidate = next(self.observe_candidates(agent), None)
            if candidate:
                item, observation = candidate
                if observation.priority:
                    self.inspection = (agent.id, item, observation, t)
                    self.event(agent, f'INSPECTION_HOLD|{item["id"]}', f'D{d.id} inspecting {observation.label}. Convoy continuing')
                else:
                    self.report(agent, item, observation)
        if self.navigate(agent, wp):
            sortie.cursor += 1

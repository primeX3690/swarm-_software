"""Multi-altitude terrain survey and perimeter verification."""

from config import FLIGHT_HEIGHT_MIN
from ops import tasks
from terrain_match import TerrainMap

from .common import CivilianWorkflow, Sortie, _at, _bounds


class TerrainMapping(CivilianWorkflow):
    def __init__(self, engine, mission):
        super().__init__(engine, mission)
        self.bounds = _bounds(mission)
        x0, z0, x1, z1 = self.bounds
        self.swath = mission.get('swath', engine.cfg.swath)
        self.terrain = TerrainMap(seed=7, amp=0.7, wavelength=15.0)
        self.next_sample = {}
        boundary = [(x0, z0), (x1, z0), (x1, z1), (x0, z1), (x0, z0)]
        length = tasks.polyline_length(boundary)
        strips = tasks.split_area(self.bounds, len(self.members), self.swath)
        for i, (d, strip) in enumerate(zip(self.members, strips)):
            d.mission_data.pop('survey_samples', None)
            d.mission_data.pop('boundary_verified', None)
            d.mission_data.pop('terrain_points', None)
            high = d.target_flight_height
            live = mission.get('scene_scaled')
            low = FLIGHT_HEIGHT_MIN + 0.25 if live else max(2.25, high - 5)
            if live:
                high = max(low + 2.6, high)
            middle = (high + low) / 2
            route = [_at(p, high, 'swath') for p in strip.waypoints]
            route += [_at(p, middle, 'swath') for p in reversed(strip.waypoints)]
            start, end = i * length / len(self.members), (i + 1) * length / len(self.members)
            distances = [start] + [s for s in (x1 - x0, x1 - x0 + z1 - z0, length - z1 + z0)
                                   if start < s < end] + [end]
            route += [_at(tasks.point_along(boundary, distance), low, 'perimeter') for distance in distances]
            self.sorties[str(d.id)] = Sortie(route)
        self.status = 'Volumetric survey at two altitudes'

    def advance(self, agent, sortie, dt):
        self.scan(agent)
        wp = sortie.route[sortie.cursor]
        if wp.action == 'swath' and self.engine.t >= self.next_sample.get(agent.id, 0.0):
            self.sample_swath(agent)
            self.next_sample[agent.id] = self.engine.t + 0.5
        if self.navigate(agent, wp):
            key = 'survey_samples' if wp.action == 'swath' else 'boundary_verified'
            agent.d.mission_data.setdefault(key, []).append(tuple(agent.d.position))
            if wp.action == 'perimeter' and sortie.cursor == len(sortie.route) - 1:
                self.event(agent, f'PERIMETER_VERIFIED|{agent.id}', f'D{agent.id} verified its low-altitude boundary segment')
            sortie.cursor += 1

    def sample_swath(self, agent):
        p = agent.d.position
        x0, z0, x1, z1 = self.bounds
        if not z0 <= p.z <= z1:
            return
        half_width = min(self.swath / 2.0, p.y * 0.7)
        points = agent.d.mission_data.setdefault('terrain_points', [])
        for x in (p.x - half_width, p.x, p.x + half_width):
            if x0 <= x <= x1:
                surface = max(0.0, 0.7 + float(self.terrain.height(x, p.z)))
                points.append((float(x), surface, float(p.z)))

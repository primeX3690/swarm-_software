"""NDVI scouting, spot treatment, and refill resumption."""

import math

from ursina import Vec3

from config import FLIGHT_HEIGHT_MAX, FLIGHT_HEIGHT_MIN
from ops.spray import drift_offset

from .common import CivilianWorkflow, Sortie, _at, _bounds, _cells


class Agriculture(CivilianWorkflow):
    THRESHOLD = 50.0

    def __init__(self, engine, mission):
        super().__init__(engine, mission)
        self.rect = _bounds(mission)
        x0, z0, x1, z1 = self.rect
        self.half_cell = (
            (x1 - x0) / (2 * max(len(self.members), math.ceil((x1 - x0) / mission['swath']))),
            (z1 - z0) / (2 * max(1, math.ceil((z1 - z0) / mission['swath']))),
        )
        self.status = 'NDVI grid scouting'
        for drone, cells in zip(self.members, _cells(self.rect, mission['swath'], len(self.members))):
            drone.mission_data.pop('spot_sprays', None)
            height = drone.target_flight_height
            if mission.get('scene_scaled'):
                height = min(FLIGHT_HEIGHT_MAX, FLIGHT_HEIGHT_MIN + 1.5)
            self.sorties[str(drone.id)] = Sortie([_at(point, height, 'scan', name) for name, point in cells])

    def service(self, agent, sortie):
        d = agent.d
        if not sortie.servicing:
            super().service(agent, sortie)
            return
        if d.state != 'landed':
            return
        if sortie.service_started is None:
            sortie.service_started = self.engine.t
        if d.battery >= self.engine.cfg.reserve_min_pct + 25 and (
                self.engine.t - sortie.service_started >= min(self.engine.cfg.refill_s, 5.0)):
            if d.reactivate():
                sortie.tank_pct, sortie.service_started, sortie.servicing = 100.0, None, False
                self.event(agent, f'REFILL_COMPLETE|cell={sortie.route[sortie.cursor].name}',
                           f'D{d.id} refilled and resuming cell {sortie.route[sortie.cursor].name}')

    def advance(self, agent, sortie, dt):
        d = agent.d
        wp = sortie.route[sortie.cursor]
        if d.battery <= self.THRESHOLD or sortie.tank_pct <= self.THRESHOLD:
            sortie.servicing, sortie.dwell = True, 0.0
            d.start_rth()
            self.event(agent, f'REFILL_RTH|cell={wp.name}|tank={sortie.tank_pct:.0f}|battery={d.battery:.0f}',
                       f'D{d.id} returning for refill at 50%. Resume cell {wp.name}')
            return
        if sortie.spot is None:
            if not self.navigate(agent, wp, speed=2.4, precise=True):
                return
            sortie.spot = self._disease_at(agent, wp)
        if sortie.spot is not None:
            item, observed = sortie.spot
            target = tuple(item['pos'])
            wind = getattr(d, 'wind', None)
            force = wind.get_force() if wind else Vec3(0, 0, 0)
            dx, dz = drift_offset((force.x, force.z), 0.5)
            spray_wp = _at((target[0] - dx, target[1] - dz), wp.y)
            if not self.navigate(agent, spray_wp, speed=1.0, precise=True):
                return
            self.report(agent, item, observed, grid_cell=wp.name)
            sortie.tank_pct = max(0.0, sortie.tank_pct - 25.0)
            d.mission_data.setdefault('spot_sprays', []).append((wp.name, *target))
            self.event(agent, f'SPOT_SPRAY|{wp.name}|tank={sortie.tank_pct:.0f}', f'D{d.id} treated cell {wp.name}')
            sortie.spot = None
        sortie.cursor += 1

    def _disease_at(self, agent, wp):
        for item, observation in self.observe_candidates(agent, {'crop_disease'}):
            x, z = item['pos']
            if abs(x - wp.x) < self.half_cell[0] and abs(z - wp.z) < self.half_cell[1]:
                return item, observation
        i, j = map(int, wp.name.split(':'))
        diseased = (i + 3 * j) % 5 in (1, 3)
        sample = {'red': 0.32, 'nir': 0.44} if diseased else {'red': 0.13, 'nir': 0.68}
        observed = agent.perception.sensor.observe('crop_disease', (0, 0), agent._detect_radius(), sample)
        if observed is not None:
            return {'id': f'crop-cell-{self.mission["id"]}-{wp.name}', 'pos': (wp.x, wp.z),
                    'kind': 'crop_disease'}, observed
        return None

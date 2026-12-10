"""Simulated civilian parcel delivery."""

import math

from config import FLIGHT_HEIGHT_MIN

from .common import CivilianWorkflow, Sortie, _at


def _letters(index):
    letters = ''
    while index >= 0:
        index, value = divmod(index, 26)
        letters = chr(ord('A') + value) + letters
        index -= 1
    return letters


class Delivery(CivilianWorkflow):
    def __init__(self, engine, mission):
        super().__init__(engine, mission)
        a, b = mission['polyline'][0], mission['polyline'][-1]
        live = mission.get('scene_scaled')
        mission['corridors'] = {}
        for i, drone in enumerate(self.members):
            fraction = (i + 0.5) / len(self.members)
            end = (a[0] + fraction * (b[0] - a[0]), a[1] + fraction * (b[1] - a[1]))
            origin = drone.home_position
            cruise = drone.target_flight_height
            drop_y = min(cruise, FLIGHT_HEIGHT_MIN + 0.5 if live else 5.0)
            name = f'Drop-Point {_letters(i)}'
            stage = (origin.x * 0.7 + end[0] * 0.3, origin.z * 0.7 + end[1] * 0.3)
            route = [_at(stage, cruise), _at(end, cruise), _at(end, drop_y, 'drop', name)]
            self.sorties[str(drone.id)] = Sortie(route)
            corridor = [(wp.x, wp.y, wp.z) for wp in route]
            mission['corridors'][str(drone.id)] = {'drop_point': name, 'waypoints': corridor}
            drone.mission_data['delivery_corridor'] = corridor
            drone.mission_data['drop_point'] = name
            drone.mission_data.pop('parcel_release', None)

    def advance(self, agent, sortie, dt):
        self.scan(agent)
        wp = sortie.route[sortie.cursor]
        if wp.action != 'drop':
            if self.navigate(agent, wp):
                sortie.cursor += 1
            return
        d = agent.d
        if not self.navigate(agent, wp, speed=1.2, precise=True) or math.hypot(d.velocity.x, d.velocity.z) > 0.4:
            sortie.dwell = 0.0
            return
        blocked = any(item['kind'] in ('drop_zone_blocked', 'person_in_zone', 'weather_abort')
                      and math.dist(item['pos'], (wp.x, wp.z)) <= agent._detect_radius()
                      for item in self.engine.world_anomalies)
        sortie.dwell += dt
        if sortie.dwell >= 0.65:
            if blocked:
                self.event(agent, f'DROP_ABORT|{wp.name}', f'{wp.name} blocked. Returning with parcel')
            else:
                d.mission_data['parcel_release'] = (wp.name, wp.x, wp.z)
                self.event(agent, f'PARCEL_RELEASED|{wp.name}|{wp.x:.3f},{wp.z:.3f}', f'Parcel released at {wp.name}')
            sortie.cursor += 1

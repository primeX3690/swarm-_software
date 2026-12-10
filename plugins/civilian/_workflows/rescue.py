"""Thermal search and medical rendezvous."""

import math

from .common import CivilianWorkflow, Sortie, _at, _bounds, _cells


class Rescue(CivilianWorkflow):
    def __init__(self, engine, mission):
        super().__init__(engine, mission)
        rect = _bounds(mission)
        center = ((rect[0] + rect[2]) / 2, (rect[1] + rect[3]) / 2)
        zones = sorted((cell for zone in _cells(rect, mission['swath'], 1) for cell in zone),
                       key=lambda cell: math.dist(center, cell[1]))
        self.beacons = {}
        self.assists = {}
        self.ground_reports = {}
        self.gcs_confirmed = set()
        self.supply = {str(d.id) for d in self.members if 'drop_kit' in getattr(d, 'capabilities', ())}
        if not self.supply and len(self.members) > 1:
            self.supply.add(str(self.members[-1].id))
        self.status = 'Expanding thermal grid search'
        for d in self.members:
            d.mission_data.pop('sar_assignment', None)
            d.mission_data['sar_role'] = 'Medical support' if str(d.id) in self.supply else 'Thermal search'
        for i, d in enumerate(self.members):
            owned = [(name, point) for name, point in zones
                     if int(((math.atan2(point[1] - center[1], point[0] - center[0]) % math.tau)
                             / math.tau) * len(self.members)) == i]
            self.sorties[str(d.id)] = Sortie([_at(p, d.target_flight_height, 'search', name) for name, p in owned])

    def _locate(self, agent, item, observation):
        pos = tuple(item['pos'])
        candidates = [self.engine.agents[i] for i in self.supply if i != agent.id and
                      self.engine.by_id[i].state == 'flying' and i not in self.assists]
        if candidates:
            nearest = min(candidates, key=lambda a: math.dist(pos, (a.d.position.x, a.d.position.z))).id
        else:
            nearest = None
        self.report(agent, item, observation, medical_drone=nearest, relay_to_gcs=True)
        cue = {'aid': item['id'], 'pos': list(pos), 'to': nearest, 'mission': self.mission['id']}
        self.beacons[agent.id] = (self.engine.t, cue)
        agent.send('SAR_ASSIST', cue, ttl=8)
        self.event(agent, f'SAR_ORBIT|{item["id"]}|{pos}', f'D{agent.id} orbiting located survivor')

    def receive_assist(self, agent, source, body):
        if self.handles(agent) and body.get('mission') == self.mission['id'] and body.get('to') == agent.id:
            if agent.id in self.supply and agent.d.state == 'flying' and not self.sorties[agent.id].returning:
                self.assists.setdefault(agent.id, body)
                agent.d.mission_data['sar_assignment'] = body

    def receive_report(self, agent, body):
        if body.get('relay_to_gcs') and body.get('mission') == self.mission['id']:
            self.ground_reports.setdefault(body['aid'], {})[agent.id] = body

    def tick(self, *, returning=False):
        super().tick(returning=returning)
        for aid, carriers in self.ground_reports.items():
            if aid in self.gcs_confirmed:
                continue
            for node, body in carriers.items():
                if not self.engine.can_reach_ground(self.engine.by_id[node]):
                    continue
                self.gcs_confirmed.add(aid)
                self.engine.push_cloud(body)
                self.engine.alerts.append((self.engine.t, f"SURVIVOR LOCATED | {tuple(body['loc'])} | "
                                           f"Photo Captured [{body['photo']}]", body['by']))
                break

    def fly(self, agent, dt):
        sortie = self.sorties[agent.id]
        if agent.id in self.assists or agent.id in self.beacons:
            self.advance(agent, sortie, dt)
        elif agent.id in self.supply and sortie.cursor >= len(sortie.route) and any(
                other.cursor < len(other.route) and self.engine.by_id[node].state != 'destroyed'
                for node, other in self.sorties.items()):
            d = agent.d
            self.navigate(agent, _at((d.position.x, d.position.z), d.target_flight_height), precise=True)
        else:
            super().fly(agent, dt)

    def advance(self, agent, sortie, dt):
        d = agent.d
        cue = self.assists.get(agent.id)
        if cue:
            if self.navigate(agent, _at(cue['pos'], d.target_flight_height), speed=2.0):
                self.event(agent, f'MEDICAL_RENDEZVOUS|{cue["aid"]}', f'D{d.id} medical support on scene')
                del self.assists[agent.id]
            return
        beacon = self.beacons.get(agent.id)
        if beacon:
            started, cue = beacon
            elapsed = self.engine.t - started
            if elapsed <= 12.0:
                angle = elapsed * 0.38
                radius = max(2.5, self.engine.cfg.sep_radius * 1.4)
                x, z = cue['pos']
                self.navigate(agent, _at((x + radius * math.cos(angle), z + radius * math.sin(angle)),
                                         d.target_flight_height), speed=2.5)
                return
            del self.beacons[agent.id]
        if sortie.cursor >= len(sortie.route):
            return
        for item, observation in self.observe_candidates(agent):
            if item['kind'] == 'survivor' and observation.sensor == 'THERMAL':
                self._locate(agent, item, observation)
                return
            self.report(agent, item, observation)
        if self.navigate(agent, sortie.route[sortie.cursor]):
            sortie.cursor += 1

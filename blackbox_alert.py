"""Simulation-only last-gasp recording, authenticated mesh forwarding, and GCS delivery."""

import json
import math
import os
from dataclasses import dataclass
from uuid import uuid4

from geo import LocalFrame
from navigation import AIRBORNE_STATES, gnss_available, nav_pos


CAPTURE_TAMPER = 'CAPTURE_TAMPER'
ENTANGLED_STALL = 'ENTANGLED_STALL'
FREEFALL_MOTOR_FAIL = 'FREEFALL_MOTOR_FAIL'
CAUSES = (CAPTURE_TAMPER, ENTANGLED_STALL, FREEFALL_MOTOR_FAIL)
KIND = 'EMERGENCY_BURST'
LEAD_S = 0.5
FLOOR = 0.3
GRAVITY = 9.80665


@dataclass(frozen=True)
class FlightSample:
    airborne: bool
    tilt_rad: float
    motor_stalled: bool
    thrust_ratio: float
    flow_speed: float | None
    gps_speed: float | None
    vertical_acceleration: float
    vertical_speed: float


def classify(sample):
    if not sample.airborne:
        return None
    if sample.motor_stalled and sample.tilt_rad >= math.radians(55):
        return CAPTURE_TAMPER
    propulsion_loss = sample.motor_stalled or sample.thrust_ratio < 0.25
    ballistic_descent = sample.vertical_acceleration <= -0.85 * GRAVITY and sample.vertical_speed < -0.35
    if ballistic_descent or (propulsion_loss and sample.vertical_acceleration <= -0.7 * GRAVITY
                             and sample.vertical_speed <= 0.0):
        return FREEFALL_MOTOR_FAIL
    motion = [speed for speed in (sample.flow_speed, sample.gps_speed) if speed is not None]
    if sample.thrust_ratio >= 1.35 and motion and max(motion + [abs(sample.vertical_speed)]) <= 0.08:
        return ENTANGLED_STALL
    return None


def impact_eta(height, vertical_speed):
    height = max(0.0, height - FLOOR)
    return (vertical_speed + math.sqrt(vertical_speed ** 2 + 2 * GRAVITY * height)) / GRAVITY


@dataclass
class SimulatedFault:
    started: float
    shutdown: float
    altitude: float
    initial_vy: float
    sample: FlightSample


class Blackbox:
    def __init__(self, engine):
        self.engine = engine
        self.faults = {}
        self.contacts = {}
        self.outbox = {}
        self.delivered = {}
        self._cipher = None
        self._next_retry = 0.0
        self._datum = LocalFrame(0.0, 0.0)
        self.rf_link = lambda a, b: True
        self.gps_available = gnss_available

    def inject(self, drone, cause):
        """Start a reproducible sensor fault in the simulator at the current position."""
        key = str(drone.id)
        if cause not in CAUSES:
            raise ValueError(cause)
        if not self._airborne(drone) or key in self.faults:
            return False
        altitude = drone.position.y
        vy = min(0.0, drone.velocity.y)
        if cause == CAPTURE_TAMPER:
            sample = FlightSample(True, math.radians(68), True, 0.0, 0.0, 0.0, 0.0, 0.0)
        elif cause == ENTANGLED_STALL:
            sample = FlightSample(True, 0.0, False, 1.6, 0.0, 0.0, 0.0, 0.0)
        else:
            sample = FlightSample(True, 0.0, True, 0.0, None, None, -GRAVITY, vy)
        delay = impact_eta(altitude, vy) if cause == FREEFALL_MOTOR_FAIL else 1.0
        t = self.engine.t
        self.contacts.pop(key, None)
        self.faults[key] = SimulatedFault(t, t + delay, altitude, vy, sample)
        return True

    def controls(self, drone):
        return str(drone.id) in self.faults

    @staticmethod
    def _airborne(drone):
        return drone.state in AIRBORNE_STATES and drone.position.y > FLOOR

    def _sample(self, drone):
        flow = getattr(drone, 'optical_flow_velocity', None)
        if flow is None:
            snapshot = self.engine.agents[str(drone.id)].perception.snapshot
            flow = snapshot.velocity if snapshot is not None else None
        attitude = getattr(drone, 'attitude', (0.0, 0.0, 0.0))
        return FlightSample(
            self._airborne(drone), max(abs(attitude[0]), abs(attitude[1])),
            getattr(drone, 'motor_stalled', False), getattr(drone, 'motor_thrust_ratio', 1.0),
            math.hypot(*flow) if flow is not None else None,
            getattr(drone, 'gps_ground_speed', None) if self.gps_available(drone) else None,
            getattr(drone, 'acceleration', (0.0, 0.0, 0.0))[1], drone.velocity.y,
        )

    def tick(self, previous, now):
        for drone in self.engine.alive():
            key = str(drone.id)
            fault = self.faults.get(key)
            if fault is not None:
                self._advance(drone, fault, now)
                continue
            sample = self._sample(drone)
            cause = classify(sample)
            if cause is None:
                self.contacts.pop(key, None)
                continue
            last_cause, first, sent = self.contacts.get(key, (cause, previous, False))
            if last_cause != cause:
                first, sent = previous, False
            eta = impact_eta(drone.position.y, sample.vertical_speed) if cause == FREEFALL_MOTOR_FAIL else None
            confirmed = eta <= LEAD_S if eta is not None else cause != ENTANGLED_STALL or now - first >= 0.2
            if confirmed and not sent:
                self._capture(drone, cause, now, eta)
            self.contacts[key] = cause, first, sent or confirmed
        if self.outbox and now >= self._next_retry:
            self._next_retry = now + 0.25
            self._retry(now)

    def _advance(self, drone, fault, now):
        from ursina import Vec3

        cause = classify(fault.sample)
        key = str(drone.id)
        due = max(fault.started, fault.shutdown - LEAD_S)
        capture = now + 1e-9 >= due and key not in self.contacts
        effective = due if capture else min(now, fault.shutdown)
        elapsed = effective - fault.started
        if cause == FREEFALL_MOTOR_FAIL:
            altitude = max(FLOOR, fault.altitude + fault.initial_vy * elapsed - GRAVITY * elapsed ** 2 / 2)
            drone.position = Vec3(drone.position.x, altitude, drone.position.z)
            drone.velocity = Vec3(0, fault.initial_vy - GRAVITY * elapsed, 0)
        else:
            drone.velocity = Vec3(0, 0, 0)
        if capture:
            self._capture(drone, cause, due, fault.shutdown - due)
            self.contacts[key] = cause, due, True
            self._advance(drone, fault, now)
        elif now + 1e-9 >= fault.shutdown:
            del self.faults[key]
            self.contacts.pop(key, None)
            self.engine.kill(drone.id, sync_first=False)

    def _crypto(self):
        if self._cipher is None:
            from cryptography.hazmat.primitives.ciphers.aead import AESGCM

            self._cipher = AESGCM(AESGCM.generate_key(bit_length=256))
        return self._cipher

    def _capture(self, drone, cause, t, eta):
        from ops.mesh import make_msg

        engine = self.engine
        key = str(drone.id)
        agent = engine.agents[key]
        p, vio = drone.position, nav_pos(drone)
        evidence = agent.capture_evidence('photo', f'EMERGENCY:{cause}', critical=True, loc=(p.x, p.z))
        event_id = f'EMERGENCY:{key}:{uuid4().hex}'
        gps = None
        guard = getattr(getattr(drone, 'nav', None), 'guard', None)
        if self.gps_available(drone) and not getattr(guard, 'suspect', False):
            gps = [*(engine.frame or self._datum).to_latlon(p.x, p.z), p.y]
        payload = {
            'id': event_id, 'drone': key, 'cause': cause, 'captured_at': t, 'seconds_to_loss': eta,
            'sim_xyz': list(p), 'vio_xyz': [vio.x, p.y, vio.z], 'gps': gps,
            'gps_reference': 'mission' if engine.frame else 'simulated (0°, 0°)',
            'battery_pct': drone.battery, 'frame': evidence.eid, 'frame_sha256': evidence.sha256,
        }
        nonce = os.urandom(12)
        sealed = self._crypto().encrypt(nonce, json.dumps(payload).encode(), key.encode())
        message = make_msg(drone, KIND, {'sealed': (nonce + sealed).hex()}, ttl=8, msg_id=event_id)
        engine.log_event(drone, f'LAST_GASP|{cause}|{evidence.eid}')
        self.outbox[event_id, key] = (t + 120.0, message)
        engine.radio(agent, message)

    def accept(self, agent, message):
        """Only a receiving peer can forward an emergency to the GCS."""
        if agent.id == message['src'] or message['id'] in self.delivered:
            return
        self.outbox[message['id'], agent.id] = (self.engine.t + 120.0, dict(message))
        self._handoff(agent, message)
        if message['id'] not in self.delivered and message['ttl'] > 0:
            self.engine.radio(agent, dict(message, ttl=message['ttl'] - 1))

    def _handoff(self, agent, message):
        from cryptography.exceptions import InvalidTag

        engine = self.engine
        if not engine.can_reach_ground(agent.d):
            return
        try:
            sealed = bytes.fromhex(message['body']['sealed'])
            raw = self._crypto().decrypt(sealed[:12], sealed[12:], message['src'].encode())
            payload = json.loads(raw)
        except (InvalidTag, ValueError, KeyError, TypeError):
            return
        if payload['id'] == message['id'] and payload['drone'] == message['src']:
            self.delivered[message['id']] = dict(payload, relay=agent.id, received_at=engine.t)

    def _retry(self, now):
        for (event_id, node_id), (expiry, message) in tuple(self.outbox.items()):
            agent = self.engine.agents.get(node_id)
            if (event_id in self.delivered or now >= expiry or agent is None
                    or agent.d.state == 'destroyed' or agent.d.compromised):
                del self.outbox[event_id, node_id]
                continue
            if node_id != message['src']:
                self._handoff(agent, message)
            if event_id not in self.delivered and message['ttl'] > 0:
                forwarded = message if node_id == message['src'] else dict(message, ttl=message['ttl'] - 1)
                self.engine.radio(agent, forwarded)

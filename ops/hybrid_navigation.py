"""Compose the live offline preference with simulated link and navigation faults."""

import math

import config
from navigation import AIRBORNE_STATES
from physics import apply_sensor_noise
from terrain_match import MapMatcher, TerrainMap
from ursina import Vec3


class LocalFixes:
    def __init__(self, terrain):
        self.matcher = MapMatcher(terrain, search_radius=4, grid_step=0.5, step_m=1.2,
                                  n_samples=6, alt_sigma=0.09, min_rough=0.22)
        self.pad_timer = 0.0

    def update(self, drone, nav, dt):
        position = drone.position
        self.matcher.step(position, Vec3(nav.x, position.y, nav.z), nav)
        if drone.state != 'rth':
            self.pad_timer = 0.0
            return
        home = drone.home_position
        if math.hypot(position.x - home.x, position.z - home.z) > 4.0:
            self.pad_timer = 0.0
            return
        self.pad_timer += dt
        if self.pad_timer >= 0.1:
            self.pad_timer = 0.0
            # Simulated downward camera observes the known takeoff pad within range.
            relative = Vec3(position.x - home.x, 0, position.z - home.z)
            measured = apply_sensor_noise(relative, sigma=0.07)
            nav.position_fix(home.x + measured.x, home.z + measured.z, 0.07)
            nav.anchor_age = 0.0


class HybridNavigation:
    DENIAL_TESTS = frozenset(('f2', 'g', 'q', 'v'))

    def __init__(self):
        self.manual_offline = False
        self.offline = False
        self._signal_outages = {}
        self._terrain = TerrainMap(seed=7, amp=3.4, wavelength=15.0)

    def reset_outages(self):
        self._signal_outages.clear()

    def refresh(self, drones, engine, spectrum, scenario, dt=0.0):
        outage = False
        live_ids = {drone.id for drone in drones}
        for drone_id in self._signal_outages.keys() - live_ids:
            del self._signal_outages[drone_id]
        for drone in drones:
            elapsed = self._signal_outages.get(drone.id, 0.0)
            weak = drone.state in AIRBORNE_STATES and drone.signal_strength < config.SIGNAL_LOST_THRESHOLD
            elapsed = min(config.SIGNAL_LOST_TIME, elapsed + dt) if weak else max(0.0, elapsed - dt * 2)
            if elapsed:
                self._signal_outages[drone.id] = elapsed
            else:
                self._signal_outages.pop(drone.id, None)
            outage |= elapsed >= config.SIGNAL_LOST_TIME
        self.offline = (
            self.manual_offline or spectrum.jammer_active or outage
            or (engine is not None and engine.cut_gps_all)
            or (scenario is not None and scenario.key in self.DENIAL_TESTS)
        )
        if engine is not None:
            engine.hybrid_offline = self.offline
        for drone in drones:
            drone.hybrid_gnss_denied = self.offline
            if self.offline and getattr(drone, 'local_nav_fixes', None) is None:
                drone.local_nav_fixes = LocalFixes(self._terrain)
            elif not self.offline and getattr(drone, 'local_nav_fixes', None) is not None:
                drone.local_nav_fixes = None

    def label(self, engine):
        if self.offline:
            return "Offline VIO + Local Mesh"
        if engine and (not engine.ground_link_available or not engine.uplink_up or engine.online_mode == 'OFFLINE'):
            return "GPS + Local Mesh"
        return "GPS + Cloud"

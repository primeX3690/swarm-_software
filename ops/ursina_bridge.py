"""
ops/ursina_bridge.py — live Ursina demo triggers + HUD
===================================================================================
main.py yahan se OpsOverlay use karta hai. Legacy F-keys remain unchanged; new simulation controls use unused letters:

  F1  Mission upload      : area/corridor mission (profile ke plugin se) -> drones khud area split karke nikal padte hain
  F2  GPS + Ground link CUT (toggle)  : Ground Link: JAMMED, GPS: OFF -> swarm VIO+UWB se mission chalata rehta hai
  F3  Threat spawn        : 2 best-scored drones standoff ring pe track/contain (non-kinetic); baaki surveillance
  F4  Drone Kill / Hack   : pehli dabaan = kill (self-heal <1 s), doosri = captured-key hack (quorum revoke), phir alternate
  F5  Auto RTH            : sab base wapas + data sync (mission khatam hone par ye khud hota hai)
  F6  Battery stress      : 2 drones ki battery low -> relief rotation
  F7  Mode switch         : AUTO -> OFFLINE (P2P mesh only) -> ONLINE (gateway) cycle
  F8  Anomaly spawn       : nakli anomaly; drone guzre to ANOMALY DETECTED | Photo Captured | Location sent
  F9  Use-case cycle      : profile ke available plugins (civilian: agri/rail/perimeter/SAR/mining; defence: recon/overwatch/track)
  I/Q/V/S/R/D/B           : mesh mode, GPS test, ground-link test, reserve join, staggered RTH, vehicle-profile selection, battery rotation
HUD (left-bottom): Profile/Alt, Ground vs Mesh link, GPS/Nav source, Online/Offline, Tasks, DAG ledger consensus, alerts.
"""
import random
from collections import deque

from ursina import Vec3
try:
    from ursina import Entity, Mesh, color
except ImportError:            # headless test stub: no visuals
    Entity = Mesh = color = None

import config
from ops import keymap
import plugins
import profiles
from ops import sector_demo
from nav_modes import install
from navigation import AIRBORNE_STATES, gnss_available
from ops.engine import OpsEngine, OpsConfig
from ops.landing_queue import LandingQueue
from core.vehicle_profiles import set_vehicle_profile
from core.mesh_tdma import MeshTDMAScheduler
from core.ekf_fusion import EKF3
from core.autonomy_manager import AutonomyManager
from ops.sector_algorithms import action_labels, execute_action
from ops.mission_lifecycle import MissionLifecycle, formations_for, mission_geometry, parallel_track_route
from perception_plugin import SwarmMode


class OpsOverlay:
    def __init__(self, drones, notify, log_event, hud_label=None, threat_visual=None, spawn_marker=None,
                 on_kill=None, key_legend_label=None, preferred_profile=None):
        keymap.validate_keymap()
        self.drones = drones
        self.notify, self.log_event = notify, log_event
        self.hud_label, self.threat_visual, self.spawn_marker, self.on_kill = hud_label, threat_visual, spawn_marker, on_kill
        self.key_legend_label = key_legend_label
        self.engine = None
        self.swarm_mode = SwarmMode.COLLECTIVE
        self.active = False
        self.lifecycle = MissionLifecycle()
        self._formation_choices = {}
        build = profiles.build_mode()
        self._plugin_specs = plugins.discover(build)
        self._profile_plugins = {
            profile: sorted(pid for pid, spec in self._plugin_specs.items() if spec.group in profiles.allowed_groups(profile))
            for profile in ('CIVILIAN', 'DEFENCE')
        }
        self._profile_selection = {}
        self.profile = preferred_profile if self._profile_plugins.get(preferred_profile) else build
        if preferred_profile is not None and not self._profile_plugins.get(self.profile):
            self.profile = next((profile for profile, ids in self._profile_plugins.items() if ids), build)
        self.use_cases = self._profile_plugins.get(self.profile, sorted(self._plugin_specs))
        self.uc_index = 0
        self._kill_toggle = False
        self._threat_n = 0
        self._mission = None          # active mission dict (geometry for F8)
        self.launched_plugin = None
        self._anom_i = 0              # F8 press counter -> cycles the sector's anomaly kinds
        self._modes = ['AUTO', 'OFFLINE', 'ONLINE']
        self._gateway_test_index = 0
        self.frame_request = None     # (cx, cz, height) -> main.py smoothly moves the camera there
        self._zone = None             # F9 preview outline entity (use-case footprint on the ground)
        self._rth_queue = []
        self._rth_slot_timer = 0.0
        self._takeoff_queue = []
        self._sim_time = 0.0
        self.landing_queue = LandingQueue(spacing_s=0.75)
        self.takeoff_scheduler = LandingQueue(spacing_s=0.75)
        self.mesh_scheduler = MeshTDMAScheduler(max_nodes=max(1, len(drones)))
        self.mesh_tdma_enabled = False
        self._scheduled_mesh_packets = ()
        self._last_sector_result = None
        self.ekf_estimators = {}
        self.autonomy_managers = {}
        self._fusion_velocity = {}
        self._vehicle_profiles = ('QUADCOPTER', 'FIXED_WING', 'JET')
        self._vehicle_profile_index = 0
        # Sub-Mode A1 / A2 state (does not affect Mode B or existing 31+ buttons)
        self.active_defence_submode = None
        self.submode_a1 = None
        self.submode_a2 = None
        self.submode_status_text = ''
        self._submode_timer = 0.0
        self._submode_visuals = []
        self._refresh_key_legend()

    # -- helpers -----------------------------------------------------------------
    def _ensure(self):
        if self.engine is None:
            for d in self.drones:
                if getattr(d, 'nav', None) is None or d.nav.guard is None:
                    install(d)
            cfg = OpsConfig.ursina_scale()
            cfg.swap_pct = 50.0
            self.engine = OpsEngine(self.drones, cfg=cfg, profile=self.profile,
                                    pct_per_s=lambda d: config.BATTERY_DRAIN_RATE)
            self.engine.set_swarm_mode(self.swarm_mode)
            for drone in self.drones:
                node_id = str(drone.id)
                self.ekf_estimators[node_id] = EKF3((drone.position.x, drone.position.y, drone.position.z))
                self.autonomy_managers[node_id] = AutonomyManager(
                    max_distance_m=max(1.0, self.engine.cfg.ground_range),
                    min_rssi_dbm=-85.0,
                    recovery_distance_m=max(0.5, self.engine.cfg.ground_range * 0.8),
                )
                self._fusion_velocity[node_id] = (drone.velocity.x, drone.velocity.y, drone.velocity.z)
        return self.engine

    def toggle_swarm_mode(self):
        self.swarm_mode = SwarmMode.EDGE if self.swarm_mode == SwarmMode.COLLECTIVE else SwarmMode.COLLECTIVE
        if self.engine is not None:
            self.engine.set_swarm_mode(self.swarm_mode)
        return self.swarm_mode

    @property
    def can_switch_profile(self):
        return all(self._profile_plugins.values())

    @property
    def profile_name(self):
        return {'CIVILIAN': 'Civilian', 'DEFENCE': 'Defense', 'FULL': 'Full'}[self.profile]

    def switch_profile(self, clear_scenario):
        if not self.can_switch_profile:
            self.notify("Profile switch requires both profiles in this build")
            return False
        armed = any(d.state == 'grounded' and getattr(d, 'takeoff_enabled', False) for d in self.drones)
        if self._takeoff_queue or armed or any(d.state in AIRBORNE_STATES for d in self.drones):
            self.notify("Finish landing before switching profiles")
            return False

        # Scenario callbacks run while their original engine and scene are still available.
        clear_scenario()
        self._profile_selection[self.profile] = self.current_plugin()
        self.profile = 'DEFENCE' if self.profile != 'DEFENCE' else 'CIVILIAN'
        self.use_cases = self._profile_plugins[self.profile]
        previous = self._profile_selection.get(self.profile)
        self.uc_index = self.use_cases.index(previous) if previous in self.use_cases else 0
        self.active = False
        self.lifecycle = MissionLifecycle()
        self._mission = self.launched_plugin = self._last_sector_result = None
        self._anom_i = 0
        self._rth_queue.clear()
        self.landing_queue = LandingQueue(spacing_s=0.75)
        if self.engine is not None:
            self.engine.clear_mission()
            self.engine.profile = self.profile
            self.engine.responder_slots = 2
            self.engine.cfg.standoff = config.OPS_STANDOFF_M
        if self.hud_label is not None:
            self.hud_label.text = ''
        if self.threat_visual is not None:
            self.threat_visual(None)
        self._show_zone(self._current_spec())
        self.request_frame()
        self._refresh_key_legend()
        self.notify(f"{self.profile_name} profile selected. Start / Upload [F1] when ready.")
        return True

    def drone_cognition(self, drone_id):
        if not self.active or self.engine is None:
            return 0, ''
        agent = self.engine.agents.get(str(drone_id))
        priority, status = agent.perception.status(self.engine.t) if agent else (0, '')
        source = 'EDGE-AI' if self.swarm_mode == SwarmMode.EDGE else 'SWARM AI'
        return priority, f'{source}: {status}' if status else ''

    def cognitive_status(self):
        events = []
        for drone in self.drones:
            priority, status = self.drone_cognition(drone.id)
            if priority:
                events.append((priority, f'D{drone.id} | {status}'))
        if events:
            return max(events)[1]
        if self.active and self.lifecycle.phase == 'Autonomous Patrol':
            source = 'EDGE-AI' if self.swarm_mode == SwarmMode.EDGE else 'SWARM AI'
            if self.profile == 'DEFENCE':
                matchers = [d.local_nav_fixes.matcher for d in self.drones
                            if d.state == 'flying' and getattr(d, 'local_nav_fixes', None) is not None]
                if matchers:
                    fixed = sum(matcher.fixes > 0 for matcher in matchers)
                    return f'{source}: Simulated terrain fixes {fixed}/{len(matchers)}'
            return f'{source}: Scanning mission area'
        return ''

    def current_plugin(self):
        return self.use_cases[self.uc_index % len(self.use_cases)] if self.use_cases else None

    def _current_spec(self):
        pid = self.current_plugin()
        return self._plugin_specs.get(pid) if pid else None

    def formation_options(self):
        return formations_for(self._current_spec())

    def selected_formation(self, spec=None):
        spec = spec or self._current_spec()
        options = formations_for(spec)
        return options[self._formation_choices.get(spec.id, 0)] if options else None

    def select_formation(self, index):
        spec = self._current_spec()
        options = formations_for(spec)
        if index >= len(options):
            return False
        self._formation_choices[spec.id] = index
        self._show_zone(spec)
        self.notify(f"{options[index].name} selected for the next mission")
        return True

    def _refresh_key_legend(self):
        if self.key_legend_label is None:
            return
        spec = self._current_spec()
        labels = action_labels(spec.group, spec.sector, spec.id) if spec else ('No sector', 'No sector', 'No sector')
        self.key_legend_label.text = "\n".join(
            keymap.legend_lines() +
            (f"Action A: {labels[0]}  N: {labels[1]}  W: {labels[2]}",)
        )

    def _cycle_sector(self, step):
        if not self.use_cases:
            self.notify("Sector cycle - no plugins available in this build")
            return True
        self.uc_index = (self.uc_index + step) % len(self.use_cases)
        spec = self._current_spec()
        self._show_zone(spec)
        self.request_frame()
        self._refresh_key_legend()
        self.notify(f"Sector: {spec.sector} [{spec.group}] — {spec.title}")
        return True

    def _run_sector_action(self, action_number, scenario=None):
        spec = self._current_spec()
        if spec is None:
            self.notify("Sector action - no active sector")
            return scenario is None
        half = self._half()
        bounds = (-half, -half, half, half)
        try:
            self._last_sector_result = execute_action(
                spec.group, spec.sector, action_number, self.drones, bounds, spec.id,
            )
        except (ValueError, RuntimeError) as exc:
            self.notify(f"Sector action unavailable: {exc}")
            return scenario is None
        count = len(self._last_sector_result) if hasattr(self._last_sector_result, '__len__') else 1
        labels = action_labels(spec.group, spec.sector, spec.id)
        if scenario is not None:
            scenario.name = labels[action_number - 1]
            scenario.cleanup.callback(setattr, self, '_last_sector_result', None)
        self.notify(f"{keymap.CONTEXT_BINDINGS[action_number + 1][0].upper()} - {labels[action_number - 1]}: {count} result(s)")
        return True

    def _join_mesh_node(self, node_id):
        challenge = self.mesh_scheduler.begin_join(node_id)
        if challenge.get('state') == 'joined':
            return True
        proof = self.mesh_scheduler.make_join_proof(challenge)
        return self.mesh_scheduler.complete_join(node_id, proof)

    def _schedule_mesh_state(self):
        if not self.mesh_tdma_enabled:
            self._scheduled_mesh_packets = ()
            return
        live_ids = {str(d.id) for d in self.drones if d.state != 'destroyed'}
        for node_id in tuple(self.mesh_scheduler.members):
            if node_id not in live_ids:
                self.mesh_scheduler.leave(node_id, self.mesh_scheduler.leave_token(node_id))
        now_ms = int(self._sim_time * 1000)
        scheduled = []
        for drone in self.drones:
            if drone.state in ('takeoff', 'flying', 'rth', 'landing'):
                self._join_mesh_node(drone.id)
            if str(drone.id) not in self.mesh_scheduler.members:
                continue
            pose = getattr(drone, 'estimated_position', drone.position)
            payloads = {
                'VIO': (float(pose.x), float(pose.y), float(pose.z)),
                'BATTERY': float(drone.battery),
                'DAG': int(drone.dag.size()),
            }
            scheduled.extend(
                self.mesh_scheduler.packet_slot(
                    drone.id, kind, payload, now_ms, interval_ms=self._last_dt * 1000.0,
                )
                for kind, payload in payloads.items()
            )
            agent = self.engine.agents[str(drone.id)]
            for packet in scheduled[-len(payloads):]:
                if packet['transmit_now']:
                    agent.send(packet['kind'], packet['payload'], ttl=1)
        self._scheduled_mesh_packets = tuple(scheduled)

    def _update_fusion_and_autonomy(self, dt):
        if dt <= 0.0:
            return
        for drone in self.drones:
            node_id = str(drone.id)
            estimator = self.ekf_estimators[node_id]
            velocity = (float(drone.velocity.x), float(drone.velocity.y), float(drone.velocity.z))
            previous = self._fusion_velocity[node_id]
            accel = getattr(
                drone, 'acceleration',
                tuple((velocity[i] - previous[i]) / dt for i in range(3)),
            )
            estimator.predict(accel, dt, wind_sigma=float(getattr(drone, 'wind_sigma', 0.0)),
                              low_light=bool(getattr(drone, 'low_light', False)),
                              gyro=getattr(drone, 'angular_rates', (0.0, 0.0, 0.0)))
            measured_attitude = getattr(drone, 'attitude', None)
            if measured_attitude is not None:
                estimator.update_attitude(measured_attitude)
            flow = getattr(drone, 'optical_flow_velocity', (velocity[0], velocity[2]))
            estimator.update_optical_flow(
                float(flow[0]), float(flow[1]), quality=float(getattr(drone, 'vio_quality', 1.0)),
                low_light=bool(getattr(drone, 'low_light', False)),
            )
            lidar = getattr(drone, 'lidar_altitude', drone.position.y)
            barometer = getattr(drone, 'barometer_altitude', drone.position.y)
            estimator.update_lidar_altitude(float(lidar))
            estimator.update_barometer(float(barometer))
            gps_ok = not self.engine.cut_gps_all and not getattr(drone, 'gnss_jammed', False) and gnss_available(drone)
            gps = getattr(drone, 'gps_position', (drone.position.x, drone.position.y, drone.position.z))
            estimator.update_gps(gps, available=gps_ok)
            drone.fused_position = estimator.position
            drone.fused_velocity = estimator.velocity
            drone.fused_attitude = estimator.attitude
            drone.fused_angular_rates = estimator.angular_rates
            self._fusion_velocity[node_id] = velocity

            manager = self.autonomy_managers[node_id]
            base_x, base_z = self.engine.cfg.base
            distance = ((drone.position.x - base_x) ** 2 +
                        (drone.position.z - base_z) ** 2) ** 0.5
            rssi_percent = float(getattr(drone, 'signal_strength', 100.0))
            rssi = -100.0 + 0.6 * max(0.0, min(100.0, rssi_percent))
            if not self.engine.ground_link_available:
                rssi = -120.0
            drone.autonomy_mode = manager.update(distance, rssi, dt)

    def _half(self):
        return config.GROUND_SIZE * 0.4 if hasattr(config, 'GROUND_SIZE') else 16

    def _geometry(self, spec):
        """Build the preview using the same scaled mission inputs as upload."""
        mission = self._sector_mission(spec, self.selected_formation(spec), 1, 4.0, 3.5)
        return mission.get('polyline') or mission.get('path') or mission_geometry(self._half())[1]

    def _sector_mission(self, spec, formation, count, swath, speed):
        half = self._half()
        rect, loop, line = mission_geometry(half)
        route = loop if spec.sector == 'security' else line
        if spec.sector in ('railway', 'utilities', 'pipeline', 'gas_inspection') and formation.pattern == 'tracks':
            route = parallel_track_route(line, min(3.5, half * 0.2))
        return spec.mission(
            rect=rect, polyline=route, footprint=loop, route=(line[0], line[-1]), path=line,
            n_drones=count, swath=swath, speed=speed, spacing=half / max(count, 6),
        )

    def _show_zone(self, spec):
        """Draw the selected use-case footprint on the ground (so F9 visibly changes something)."""
        if Entity is None:
            return
        pts = self._geometry(spec)
        verts = [Vec3(x, 0.15, z) for x, z in pts]
        if self._zone is None:
            self._zone = Entity(color=color.rgba(1, 0.85, 0.1, 0.9))
        self._zone.model = Mesh(vertices=verts, mode='line', thickness=4)
        self._zone.enabled = True

    def proof_lines(self):
        """14-point proof for the CURRENT use-case/sector (measured by tools/sector_matrix.py, cached in reports/sector_matrix.json)."""
        import json
        import os
        pid = self.current_plugin()
        path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'reports', 'sector_matrix.json')
        if pid is None:
            return ["14-POINT PROOF - no plugin in this build"]
        if not os.path.exists(path):
            return ["14-POINT PROOF - run:  python tools/sector_matrix.py   (creates reports/sector_matrix.json)"]
        try:
            data = json.load(open(path, encoding='utf-8'))
            row = next(r for r in data['rows'] if r['plugin'] == pid)
        except Exception:
            return [f"14-POINT PROOF - no cached row for {pid}: python tools/sector_matrix.py --plugin {pid}"]
        names = dict(data['points'])
        out = [f"14-POINT PROOF  |  {row['group'].upper()} / {row['title']}  (P = close)"]
        for n in range(1, 15):
            v = row['verdict'].get(str(n))
            tag = 'n/a ' if v is None or (n == 13 and not v) else ('PASS' if v else 'FAIL')
            out.append(f"{n:>2}. [{tag}] " + str(names.get(n, names.get(str(n), ''))).replace('<', 'under ').replace('>', ''))
        if self.engine is not None:
            done, tot = self.engine.tasks_progress()
            out.append(f"live now: tasks {done}/{tot}, mode {self.engine.online_mode}, GPS {'OFF' if self.engine.cut_gps_all else 'ON'}")
        return out

    def request_frame(self):
        """Ask main.py to frame the whole arena (mission area + altitude) in the camera."""
        h = self._half()
        self.frame_request = (0.0, h * 0.15, h * 2.9)

    def stop(self):
        """Hand control back to manual Mode A/B + formation keys (M, 1-4 ...). F1 resumes ops."""
        if self.active:
            self.active = False
            self.lifecycle.finish_manually()
            self.notify("Mission ops paused - manual mode (F1 = resume mission)")

    def stop_for_operator_return(self):
        if self.lifecycle.mission is not None:
            self.active = False
            self.lifecycle.finish_manually(returning=True)
        for drone in self.drones:
            if drone.state in ('grounded', 'takeoff'):
                drone.start_landing()

    def kill_random(self, scenario=None):
        """K key when ops engine exists: kill through the engine so agents/auctions stay consistent."""
        eng = self._ensure()
        fl = [d for d in self.drones if d.state == 'flying' and not d.compromised]
        if len(fl) < 2:
            self.notify("K - Need at least two eligible flying aircraft")
            return False
        v = random.choice(fl)
        eng.kill(v.id)
        if self.on_kill:
            if scenario is None:
                self.on_kill(v)
            else:
                self.on_kill(v, scenario)
        self.notify(f"K - Drone D{v.id} lost: peers re-auction its task, DAG data merged")
        return True

    def start_autonomous(self, offline):
        if self.lifecycle.phase in ('Auto RTL', 'Operator Return') and any(
            drone.state in AIRBORNE_STATES for drone in self.drones
        ):
            self.notify("F1 - Wait for landing to finish before starting a new mission")
            return False
        engine = self._ensure()
        engine.hybrid_offline = offline
        return self._launch(engine, autonomous=True)

    def _launch(self, eng, *, relaunch=True, autonomous=False):
        pid = self.current_plugin()
        if pid is None:
            self.notify("F1 - no plugin available in this build")
            return False
        preload = autonomous and not eng.ground_link_available
        if not eng.ground_link_available and not preload:
            self.notify("F1 - Ground link cut: mission upload refused")
            return False
        members = [d for d in self.drones if d.state != 'destroyed']
        if not members:
            self.notify("F1 - No aircraft available")
            return False
        spec = plugins.get(pid, self.profile)
        if spec.configure:
            spec.configure(eng)
        formation = self.selected_formation(spec)
        mission = self._sector_mission(spec, formation, len(members), eng.cfg.swath, eng.cfg.speed)
        mission['plugin_id'] = spec.id
        workflow_factory = spec.operational_factory() if autonomous else None
        if workflow_factory is not None:
            mission['members'] = [str(d.id) for d in members]
            mission['scene_scaled'] = True
        if autonomous and mission['kind'] == 'formation_patrol':
            mission['members'] = [str(d.id) for d in members]
            mission['start_delay'] = 0.0
        if autonomous:
            # Old task IDs can repeat in the new mission. Keep only unrelated in-flight packets.
            eng.mesh.q = deque(packet for packet in eng.mesh.q
                               if packet[2]['kind'] not in ('MISSION', 'CBAA', 'PERCEPTION_SAMPLE', 'INSPECTION'))
        ok = eng.upload_mission(mission, onboard=preload, workflow_factory=workflow_factory)
        if not ok:
            self.notify("F1 - Ground link cut: mission upload refused")
            return False
        if relaunch:
            self._rth_queue.clear()
            for drone in members:
                drone.takeoff_enabled = True
            self._takeoff_queue = [d for d in self.drones if d.state == 'landed']
            self.takeoff_scheduler = LandingQueue(spacing_s=0.75)
            for d in self._takeoff_queue:
                self.takeoff_scheduler.enqueue(d.id, operation='takeoff')
        self._mission, self._anom_i = mission, 0
        self.launched_plugin = pid
        eng.mission_done_logged = False
        self.active = True
        if autonomous:
            for drone in members:
                drone._ops_rth_logged = False
            self.lifecycle.start(eng, mission, formation, self._half())
        self._show_zone(spec)
        self.request_frame()
        self.notify(f"F1 - Mission {'loaded onboard' if preload else 'uploaded'}: {spec.title}")
        self.log_event(f"OPS_MISSION_{pid}")
        return True

    # -- keys ---------------------------------------------------------------------
    def key(self, k, scenario=None):
        if k in keymap.CONTEXT_BINDINGS_KEYS:
            if k == 'x':
                return self._cycle_sector(-1)
            if k == 'z':
                return self._cycle_sector(1)
            return self._run_sector_action({'a': 1, 'n': 2, 'w': 3}[k], scenario)
        if k in keymap.NEW_BINDINGS_KEYS:
            return self._new_key(k, scenario)
        if k not in ('f1', 'f2', 'f3', 'f4', 'f5', 'f6', 'f7', 'f8', 'f9'):
            return False
        if k == 'f9':
            if not self.use_cases:
                self.notify("F9 - no plugins in this build")
                return True
            self.uc_index = (self.uc_index + 1) % len(self.use_cases)
            s = self._current_spec()
            self._show_zone(s)
            self.request_frame()
            self._refresh_key_legend()
            self.notify(f"F9 - Use-case {self.uc_index % len(self.use_cases) + 1}/{len(self.use_cases)}: {s.title}  [{s.group}/{s.sector}]  - F1 = launch")
            return True
        eng = self._ensure()
        needs_mission = k in ('f3', 'f4', 'f6', 'f8') if scenario else k not in ('f1', 'f5')
        if needs_mission and not self.active:
            if not self._start_for_test(eng, scenario):
                return scenario is None
            self.notify(f"Auto-started mission ({self.current_plugin()}) so {k.upper()} has something to act on")
        if k == 'f1':
            self._launch(eng)
        elif k == 'f2':
            if scenario:
                self._restore_links_after(scenario, eng)
            cut = eng.ground_link_up or not eng.cut_gps_all
            eng.cut_ground_link(cut); eng.cut_gps(cut); eng.uplink_up = not cut
            self.notify("F2 — GPS + Ground Link CUT: swarm continues on VIO + UWB mesh" if cut else "F2 — GPS + Ground Link RESTORED")
            self.log_event("OPS_LINK_GPS_" + ("CUT" if cut else "RESTORED"))
        elif k == 'f3':
            self._threat_n += 1
            tid = f"T{self._threat_n}"
            p = (random.uniform(-8, 8), random.uniform(-8, 8))
            eng.spawn_threat(p, vel=(random.uniform(-0.2, 0.2), random.uniform(-0.2, 0.2)), tid=tid)
            if scenario:
                scenario.cleanup.callback(self._end_contact, tid)
                scenario.targets = lambda: (
                    a.d for a in eng.agents.values()
                    if any(task.startswith(f'shadow-{tid}-') for task in a.my)
                )
                scenario.live_action = lambda: (
                    f"Contact {tid} - {sum(1 for _ in scenario.targets())} aircraft assigned"
                )
            if self.threat_visual:
                self.threat_visual(p)
            self.notify(f"F3 — Threat {tid} spawned: bidding -> 2 shadow drones (standoff {eng.cfg.standoff:.0f} m)")
            self.log_event(f"OPS_THREAT_{tid}")
        elif k == 'f4':
            fl = [d for d in self.drones if d.state == 'flying' and not d.compromised]
            if len(fl) < 3:
                self.notify("F4 - need at least 3 flying drones")
                return scenario is None
            v = random.choice(fl)
            if not self._kill_toggle:
                eng.kill(v.id)
                if self.on_kill:
                    if scenario is None:
                        self.on_kill(v)
                    else:
                        self.on_kill(v, scenario)
                self.notify(f"F4 — Drone D{v.id} KILLED: peers detect in under 1 s, task re-auctioned")
            else:
                eng.hack(v.id, offset=(15.0, 0.0))
                if scenario:
                    for agent in eng.agents.values():
                        agent.cleared.pop('FAKE-GHOST', None)
                    scenario.cleanup.callback(self._end_contact, 'FAKE-GHOST')
                    scenario.cleanup.callback(setattr, eng.agents[str(v.id)], 'captured', None)
                    scenario.targets = lambda: (v,)
                    scenario.live_action = lambda: (
                        f"D{v.id} {'quarantined by the trust checks' if v.compromised else 'under peer trust review'}"
                    )
                self.notify(f"F4 — Drone D{v.id} HACKED (valid key, lying): reputation -> quorum -> key revocation")
            self._kill_toggle = not self._kill_toggle
        elif k == 'f5':
            self.cancel_takeoff_queue()
            for d in self.drones:
                d.start_rth()
            self.notify("F5 — RTH: returning to base, data sync on landing")
        elif k == 'f6':
            fl = [d for d in self.drones if d.state == 'flying' and any(t for t in eng.agents[str(d.id)].my)]
            targets = random.sample(fl, min(2, len(fl)))
            if not targets:
                self.notify("F6 - No flying task holders for the rotation test")
                return scenario is None
            self._stress_batteries(targets, eng, scenario)
            self.notify(f"F6 - Battery rotation requested for {len(targets)} aircraft")
        elif k == 'f7':
            if scenario:
                self._restore_links_after(scenario, eng)
                self._gateway_test_index = (self._gateway_test_index + 1) % len(self._modes)
                eng.online_mode = self._modes[self._gateway_test_index]
                self.mesh_tdma_enabled = eng.online_mode == 'OFFLINE'
            else:
                eng.online_mode = self._modes[(self._modes.index(eng.online_mode) + 1) % len(self._modes)]
            self.notify(f"F7 — Mode: {eng.online_mode} ({'P2P mesh only' if eng.online_mode == 'OFFLINE' else 'gateway uplink'})")
        elif k == 'f8':
            pid = self.launched_plugin if scenario and self.launched_plugin else self.current_plugin()
            spec = plugins.get(pid, self.profile) if pid else None
            kind = sector_demo.pick_kind(spec, self._anom_i)
            self._anom_i += 1
            p = sector_demo.anomaly_spot(self._mission, extent=14.0)
            aid = eng.spawn_anomaly(p, kind=kind)
            if self.spawn_marker:
                if scenario:
                    self.spawn_marker(p, kind, scenario)
                else:
                    try:
                        self.spawn_marker(p, kind)
                    except TypeError:
                        self.spawn_marker(p)
            if scenario:
                scenario.cleanup.callback(eng.remove_anomaly, aid)
                scenario.targets = lambda: (a.d for a in eng.agents.values() if aid in a.anom_seen)
                scenario.live_action = lambda: (
                    f"{kind.replace('_', ' ').title()} - "
                    f"{sum(1 for _ in scenario.targets())} aircraft confirmed detection"
                )
            self.notify(f"F8 — {kind.upper()} planted" + (f" [{spec.sector}]" if spec else "") + ": fly-over -> alert + photo + location")
        return True

    def _start_for_test(self, eng, scenario):
        if scenario and self.lifecycle.phase in ('Auto RTL', 'Operator Return', 'Landed'):
            self.notify("Start / Upload [F1] before running a new mission test")
            return False
        if scenario and self._mission is not None:
            self.active = True
            return True
        return self._launch(eng, relaunch=scenario is None)

    def _end_contact(self, tid):
        eng = self.engine
        eng.clear_threat(tid)
        for agent in eng.agents.values():
            # Use the agent's existing expiry path to drop its roles and ignore late echoes.
            if tid in agent.threat_est or tid in agent.threat_roles:
                agent._clear_threat(tid, eng.t)
            else:
                agent.cleared[tid] = eng.t
        if self.threat_visual:
            self.threat_visual(None)

    def _restore_links_after(self, scenario, eng):
        flags = [(d, d.gnss_denied) for d in self.drones]
        settings = eng.ground_link_up, eng.cut_gps_all, eng.uplink_up, eng.online_mode, self.mesh_tdma_enabled

        def restore():
            eng.ground_link_up, eng.cut_gps_all, eng.uplink_up, eng.online_mode, self.mesh_tdma_enabled = settings
            for drone, denied in flags:
                drone.gnss_denied = denied
            self._scheduled_mesh_packets = ()

        scenario.cleanup.callback(restore)

    def _stress_batteries(self, targets, eng, scenario):
        # A committed rotation remains a mission event. Cancel an unused simulated debit.
        def restore_unused_debit(drone, debit):
            if drone.state == 'flying':
                drone.battery = min(100.0, drone.battery + debit)

        for drone in targets:
            before = drone.battery
            drone.battery = min(before, eng.cfg.swap_pct - 1.0)
            if scenario:
                scenario.cleanup.callback(restore_unused_debit, drone, before - drone.battery)
        if scenario:
            scenario.targets = lambda: targets
            scenario.live_action = lambda: (
                f"{len(targets)} aircraft stressed - "
                f"{sum(d.state in ('rth', 'landing', 'landed') for d in targets)} rotating"
            )

    def _new_key(self, k, scenario=None):
        eng = self._ensure()
        if not self.active and (scenario is None or k == 'b'):
            if not self._start_for_test(eng, scenario):
                return scenario is None
        if scenario and k in ('i', 'q', 'v'):
            self._restore_links_after(scenario, eng)
        if k == 'i':
            eng.online_mode = 'OFFLINE' if eng.online_mode != 'OFFLINE' else 'AUTO'
            eng.uplink_up = True
            self.mesh_tdma_enabled = eng.online_mode == 'OFFLINE'
            mode = 'P2P mesh only' if eng.online_mode == 'OFFLINE' else 'gateway when available'
            self.notify(f"I - {eng.online_mode}: {mode}; TDMA {'ON' if self.mesh_tdma_enabled else 'OFF'}")
        elif k == 'q':
            cut = not eng.cut_gps_all
            eng.cut_gps(cut)
            self.notify("Q - GPS dropout enabled; VIO + UWB navigation" if cut else "Q - GPS restored")
        elif k == 'v':
            cut = eng.ground_link_up
            eng.cut_ground_link(cut)
            eng.uplink_up = not cut
            self.notify("V - Ground link cut; onboard autonomy and local mesh remain active" if cut
                        else "V - Ground link restored")
        elif k == 's':
            reserves = [d for d in self.drones if d.state in ('grounded', 'landed')]
            if not reserves:
                self.notify("S - No grounded or landed reserve node is available to join")
                return scenario is None
            reserve = min(reserves, key=lambda d: (d.battery < eng.cfg.reserve_min_pct, d.id))
            if reserve.battery < eng.cfg.reserve_min_pct:
                self.notify(f"S - D{reserve.id} cannot join: reserve requires at least {eng.cfg.reserve_min_pct:.0f}% battery")
                return scenario is None
            if not self._join_mesh_node(reserve.id):
                self.notify(f"S - D{reserve.id} rejected by authenticated mesh join")
                return scenario is None
            if scenario:
                scenario.cleanup.callback(setattr, self, 'mesh_tdma_enabled', self.mesh_tdma_enabled)
                scenario.targets = lambda: (reserve,)
                scenario.live_action = lambda: f"D{reserve.id} authenticated - {reserve.state.upper()}"
            self.mesh_tdma_enabled = True
            joined = reserve.reactivate() if reserve.state == 'landed' else True
            if reserve.state == 'grounded':
                reserve.takeoff_enabled = True
                reserve.takeoff_delay = 0.0
            if joined:
                self.notify(f"S - Reserve D{reserve.id} joining; authenticated mesh messaging is enabled")
            else:
                self.notify(f"S - D{reserve.id} cannot join: battery below safe launch threshold")
        elif k == 'r':
            self.request_staggered_rth()
        elif k == 'd':
            if scenario:
                for drone in self.drones:
                    scenario.cleanup.callback(set_vehicle_profile, drone, drone.vehicle_profile)
                scenario.targets = lambda: self.drones
            self._vehicle_profile_index = (self._vehicle_profile_index + 1) % len(self._vehicle_profiles)
            profile = self._vehicle_profiles[self._vehicle_profile_index]
            for drone in self.drones:
                set_vehicle_profile(drone, profile)
            self.notify(f"D - Fleet vehicle profile set to {profile}")
        elif k == 'b':
            candidates = [d for d in self.drones if d.state == 'flying' and
                          self.engine.agents[str(d.id)].my]
            if not candidates:
                self.notify("B - No flying task-carrying node is available for battery rotation")
                return scenario is None
            victim = min(candidates, key=lambda d: d.battery)
            self._stress_batteries((victim,), eng, scenario)
            self.notify(f"B - D{victim.id} battery stress; task release and reserve relay enabled")
        return True

    def request_staggered_rth(self):
        self.cancel_takeoff_queue()
        self._rth_queue = sorted((d for d in self.drones if d.state == 'flying'), key=lambda d: d.id)
        self.landing_queue = LandingQueue(spacing_s=0.75)
        for drone in self._rth_queue:
            self.landing_queue.enqueue(drone.id, operation='landing')
        self._rth_slot_timer = 0.0
        self.service_flight_queues(0.0)
        total = len(self._rth_queue) + sum(d.state == 'rth' for d in self.drones)
        self.notify(f"R - Staggered RTH queued for {total} aircraft")

    def cancel_takeoff_queue(self):
        self._takeoff_queue.clear()
        self.takeoff_scheduler = LandingQueue(spacing_s=0.75)

    def service_flight_queues(self, dt):
        self._sim_time += max(0.0, dt)
        while self._takeoff_queue:
            node_id = self.takeoff_scheduler.next_due(self._sim_time, operation='takeoff')
            if node_id is None:
                break
            drone = self._takeoff_queue.pop(0)
            if str(drone.id) != node_id:
                raise RuntimeError('takeoff queue order diverged from launch queue')
            if drone.battery <= self.engine.cfg.swap_pct or not drone.reactivate():
                self.notify(f"Takeoff queue - D{drone.id} could not reactivate")
        if self._rth_queue:
            node_id = self.landing_queue.next_due(self._sim_time, operation='landing')
            if node_id is not None:
                drone = self._rth_queue.pop(0)
                if str(drone.id) != node_id:
                    raise RuntimeError('landing queue order diverged from RTH queue')
                drone.start_rth()
                self._rth_slot_timer = self.landing_queue.spacing_s
            else:
                self._rth_slot_timer = max(0.0, self._rth_slot_timer - dt)

    # -- per frame ----------------------------------------------------------------
    def pre(self, dt, *, service_queues=True, obstacles=()):
        """Decisions + messaging. Caller then moves drones."""
        self._last_dt = max(0.0, dt)
        if service_queues:
            self.service_flight_queues(dt)
        flyers = self.lifecycle.pre(dt, self.drones, bool(self._takeoff_queue)) if self.lifecycle.staging else ()
        returning = self.lifecycle.phase in ('Auto RTL', 'Operator Return', 'Landed')
        self.engine.obstacles = obstacles
        self.engine.step(dt, transit=self.lifecycle.staging, returning=returning)
        self._update_fusion_and_autonomy(dt)
        self._schedule_mesh_state()
        return self.lifecycle.transit_commands([d for d in flyers if d.state == 'flying'], dt)

    def update_standby_telemetry(self, dt):
        self._last_dt = max(0.0, dt)
        self._update_fusion_and_autonomy(dt)
        self._schedule_mesh_state()
        self.engine._update_online()

    def _clear_submode_visuals(self):
        try:
            from ursina import destroy
        except ImportError:
            destroy = None
        for ent in self._submode_visuals:
            if destroy is not None:
                try:
                    destroy(ent)
                except Exception:
                    pass
        self._submode_visuals.clear()

    def _spawn_a1_visuals(self, target_pos, start_pos):
        if Entity is None or Mesh is None or color is None:
            return
        tx, ty, tz = target_pos
        sx, sy, sz = start_pos
        bracket = Entity(
            model='cube', position=(tx, ty, tz), scale=(1.1, 1.1, 1.1),
            color=color.rgba(1.0, 0.15, 0.15, 0.7), wireframe=True, unlit=True,
        )
        pn_line = Entity(
            model=Mesh(vertices=[Vec3(sx, sy, sz), Vec3(tx, ty, tz)], mode='line', thickness=3),
            color=color.rgba(1.0, 0.25, 0.2, 0.95), unlit=True,
        )
        self._submode_visuals.extend((bracket, pn_line))

    def _spawn_a2_visuals(self, beacon, entry_positions):
        if Entity is None or Mesh is None or color is None:
            return
        bx, by, bz = beacon
        marker = Entity(
            model='sphere', position=(bx, by + 0.5, bz), scale=0.8,
            color=color.rgba(1.0, 0.45, 0.05, 0.95), unlit=True,
        )
        self._submode_visuals.append(marker)
        for ex, ey, ez in entry_positions:
            # Scale wide-area 500m-1000m coordinates into the Ursina arena for display
            line = Entity(
                model=Mesh(vertices=[Vec3(ex * 0.02, max(2.0, ey * 0.06), ez * 0.02), Vec3(bx, by + 0.5, bz)],
                           mode='line', thickness=2),
                color=color.rgba(0.2, 0.85, 1.0, 0.85), unlit=True,
            )
            self._submode_visuals.append(line)

    def toggle_mode_a1(self):
        """Toggle [Mode A1: Perimeter Track Hunter] (SUBMODE_A1_PERIMETER_MONITOR)."""
        if self.active_defence_submode == 'A1':
            self.active_defence_submode = None
            self.submode_status_text = ''
            self._clear_submode_visuals()
            self.notify('Mode A1 stopped')
            return False

        from plugins.defence.cuas_iff import TrackObservation, make_mesh_token
        from plugins.defence.submode_a1 import GCS_COMMAND_LAUNCH, PerimeterMonitorSubMode

        self._clear_submode_visuals()
        sub = PerimeterMonitorSubMode(landing_queue=self.landing_queue)
        sub.launch(trigger=GCS_COMMAND_LAUNCH)
        self.submode_a1 = sub
        self.active_defence_submode = 'A1'
        self._submode_timer = 0.0

        now = self._sim_time
        observations = (
            TrackObservation(
                track_id='FRIEND-1', position=(6.0, 8.0, 6.0),
                mesh_token=make_mesh_token('FRIEND-1', now), mesh_token_timestamp=now,
                timestamp=now,
            ),
            TrackObservation(
                track_id='CIV-1', position=(-8.0, 9.0, 4.0),
                remote_id_valid=True, npnt_valid=True, on_transit_corridor=True,
                perimeter_crossed=False, timestamp=now,
            ),
            TrackObservation(
                track_id='UNV-1', position=(10.0, 6.0, -7.0),
                velocity=(-0.5, 0.0, 0.2), rf_signature_verified=False,
                remote_id_valid=False, perimeter_crossed=True, timestamp=now,
            ),
        )
        result = sub.process_tracks(observations, self.drones)
        if result.assignments:
            assignment = next(iter(result.assignments.values()))
            assigned = next((d for d in self.drones if str(d.id) == assignment.drone_id), self.drones[0])
            self._spawn_a1_visuals(
                (10.0, 6.0, -7.0),
                (float(assigned.position.x), float(assigned.position.y), float(assigned.position.z)),
            )
            self.submode_status_text = (
                f'A1: SCANNING -> ID LOCK -> AUCTION ASSIGNED (D{assignment.drone_id} -> UNV-1)'
            )
        else:
            self.submode_status_text = 'A1: SCANNING -> ID LOCK (no eligible drone)'
        self.notify('[Mode A1: Perimeter Track Hunter] ' + self.submode_status_text)
        self.log_event('SUBMODE_A1_PERIMETER_MONITOR')
        return True

    def toggle_mode_a2(self):
        """Toggle [Mode A2: One-Way 360 Mission] (SUBMODE_A2_ONEWAY_MISSION)."""
        if self.active_defence_submode == 'A2':
            self.active_defence_submode = None
            self.submode_status_text = ''
            self._clear_submode_visuals()
            self.notify('Mode A2 stopped')
            return False

        from plugins.defence.submode_a2 import OneWayMissionSubMode

        self._clear_submode_visuals()
        sub = OneWayMissionSubMode(target_beacon=(0.0, 0.0, 0.0), spacing_m=750.0)
        drone_ids = [str(d.id) for d in self.drones if d.state != 'destroyed']
        sub.check_rail_launch((0.0, 30.0, 0.0), drone_ids)  # > 2.5g rail launch acceleration
        sub.update_link_state(radio_available=False, gps_available=False)
        plan = sub.plan_360_convergence(drone_ids, target_beacon=(0.0, 0.0, 0.0), radius_m=750.0, time_on_target_s=30.0)
        sub.engage_tot_descent()
        self.submode_a2 = sub
        self.active_defence_submode = 'A2'
        self._submode_timer = 0.0
        self._spawn_a2_visuals((0.0, 0.0, 0.0), [v.entry_position for v in plan.values()])
        self.submode_status_text = (
            f'A2: RAIL LAUNCH ({sub.last_accel_g:.1f}g) | 750m 3D DISPERSION | '
            f'RF-SILENT DEAD-RECKONING | 360° TOT ({len(plan)} nodes, RTH OFF)'
        )
        self.notify('[Mode A2: One-Way 360° Mission] ' + self.submode_status_text)
        self.log_event('SUBMODE_A2_ONEWAY_MISSION')
        return True

    def post(self, dt):
        self.engine.post(dt)
        self.lifecycle.post(self.drones)
        if self.active_defence_submode == 'A1' and self.submode_a1 is not None:
            self._submode_timer += max(0.0, dt)
            if self._submode_timer >= 2.0 and self.submode_a1.phase != 'RTH_QUEUED':
                self.submode_a1.phase = 'RENDEZVOUS'
                self.submode_status_text = (
                    'A1: SCANNING -> ID LOCK -> AUCTION ASSIGNED -> RENDEZVOUS (<1.5m, RTH queued)'
                )
        if self.hud_label is not None:
            active = sum(d.autonomy_mode == AutonomyManager.LINK_ACTIVE for d in self.drones)
            edge = len(self.drones) - active
            lines = self.engine.hud(profile_label=profiles.label(self.profile))
            lines.append(f"Autonomy: LINK_ACTIVE {active} | EDGE_AUTONOMOUS {edge}")
            if self.submode_status_text:
                lines.append(self.submode_status_text)
            self.hud_label.text = "\n".join(lines)
        self._refresh_key_legend()
        if self.engine.threats and self.threat_visual:
            th = next(iter(self.engine.threats.values()))
            self.threat_visual(tuple(th['pos']))
        elif not self.engine.threats and self.threat_visual:
            self.threat_visual(None)

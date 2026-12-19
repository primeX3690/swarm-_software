# ============================================
# main.py — SwarmOS live 3D simulation (Ursina)
# ============================================
# Bugfix pass (is file mein jo sahi kiya gaya):
#  1. Ursina() app ab SABSE PEHLE banta hai — pehle jammer Entity app se pehle ban rahi thi.
#  2. Heatmap / battery / network.process / security-label wala poora block update() se
#     bahar (column 0 pe) tha — matlab DAG sync (network.process) aur battery drain kabhi
#     chalte hi nahi the. Ab sab update() ke andar hai.
#  3. `bATTERY_LOW_THRESHOLD` typo (NameError) theek kiya.
#  4. Dead 'RTH' block hataya (d.takeoff_position / d.speed exist hi nahi karte; state
#     naam bhi 'rth' hai) — RTH Drone.move() handle karta hai.
#  5. window.color do baar set hota tha, dusra (0-255 values) poora white kar deta tha.
#  6. Jammer ka visual (0,0,0 pe, radius 5) aur logic (JAMMER_POSITION, radius 7) alag the.
#  7. 'L' (landing) key bhi reactivation list mein thi — landing dobara dabane par cancel ho jaati thi.
#  8. Compromised drone ka red color / label har frame overwrite ho jaata tha.
#  9. Comm-lines har frame 100+ Entity ban/destroy hote the — ab ek hi Mesh entity.
# 10. DAG integrity (validate_full_dag) har frame har drone pe chalta tha — ab sync tick pe.
# 11. 'K' (kill) ke baad dead drone ke pending network syncs bhi chalte the — ab purge hote hain.
# --- Design-gap pass (2nd) ---
# 13. GNSS-denied ab real hai: navigation.py Kalman belief se RTH/obstacle/threat/formation/RL chalte hain.
# 14. Jammer: spectrum.py — link budget, shared-key FHSS, spot/sweep/barrage/follower jammer, AFH;
#     jammed links band (mesh sync, cooperative ranging, comm-lines). 'U' key jammer type cycle karta hai.
# 15. DAG events Ed25519-signed (crypto_identity.py); 'J' ab sahi-hash-wali FORGED event inject karta hai.
# 16. Live altitude hold uses 6DoF dynamics and navigation still applies sensor noise.
# 17. Mode B: sirf adaptive agent velocity set karta hai (mode_b.py random-walk ab call nahi hota).
# 12. Mode B 'visited_new' heatmap ON hone par hi kaam karta tha, 'J' dobara dabane par
#     jammer band nahi hota tha, threat-pulse time.dt (~0.016) se chalta tha (pulse nahi hota tha).

import math
import os
import random
import time as pytime

import config

from ursina import (
    Ursina, Button, Entity, EditorCamera, Text, color, camera, window, time, Vec3, destroy, Mesh,
    held_keys,
)

from config import (
    SWARM_SIZE, GROUND_SIZE, MODE_A_COLOR, MODE_B_COLOR, OBSTACLE_POSITION, THREAT_POSITION,
    WIND_CHANGE_INTERVAL, BATTERY_DRAIN_RATE, BATTERY_LOW_THRESHOLD,
    NETWORK_LATENCY_MIN, NETWORK_LATENCY_MAX, PACKET_LOSS_CHANCE,
    COMMS_RADIUS, SYNC_INTERVAL, HEATMAP_DECAY_PER_SEC,
)
from config import MAX_SIM_DT, JAMMER_MODES
from physics import WindField, drain_battery
from adaptive_agent import apply_adaptive_behavior as apply_rl_behavior
from dag_consensus import sync_dags_hardened as sync_dags, inject_forged_event
from navigation import AIRBORNE_STATES, gnss_available, update_swarm_navigation, nav_pos
from spectrum import SpectrumEnvironment
from network_emulation import NetworkEmulator
import boids
from boids import apply_boids_rules, apply_stigmergy_avoidance
from heatmap import (
    GRID_RESOLUTION, create_heatmap_grid, record_visit, decay_visits, render_heatmap, cell_index,
)
from drone import Drone
from flight_wiring import PX4Shadow           # PRIMARY PX4 path: px4_nav_bridge.py (px4_drone.py does not exist)
from obstacle import create_obstacle, avoid_obstacle
from threat import create_threat, flee_threat, surround_threat
from jammer import create_jammer_zone, update_signal
from ops.ursina_bridge import OpsOverlay      # v3: mission-ops overlay (F1-F9), see ops/ursina_bridge.py
from ops.keymap import SCENARIO_NAMES, legend_lines
from ops.scenario_controller import ScenarioController
from blackbox_alert import CAPTURE_TAMPER, ENTANGLED_STALL, FREEFALL_MOTOR_FAIL
from ops.hybrid_navigation import HybridNavigation


# ------------------------------------------------
# App + window  (BUGFIX: Entity banane se PEHLE Ursina())
# ------------------------------------------------
app = Ursina(vsync=False)
# ROOT CAUSE of the F5-F9 'screen jumps to corner / nothing shows' bug: Ursina's built-in HotReloader (development mode) owns
# F5=reload code, F6=textures, F7=models, F8=shaders, F9=toggle hot-reload; it re-runs the script and shrinks/moves the window
# ('set size to (768,432)', 'reloaded in:'). Our F1-F9 mission keys clash with it, so switch it off.
try:
    from ursina import application
    _hr = getattr(application, 'hot_reloader', None)
except ImportError:      # headless test stub
    _hr = None
if _hr is not None:
    _hr.enabled = False
    _hr.hotkeys = {}
window.title = "SwarmOS — Collective vs Individual Intelligence"
window.color = color.rgb32(10, 12, 20)
window.fps_counter.enabled = True

ground = Entity(
    model='plane',
    scale=(GROUND_SIZE, 1, GROUND_SIZE),
    color=color.rgb32(18, 22, 32),
    unlit=True,
)

editor_cam = EditorCamera()
camera.position = (0, 28, -18)
camera.rotation_x = 55
camera.fov = 80

heatmap_cells, heatmap_visits, heatmap_cell_size = create_heatmap_grid()
heatmap_on = True
covered_cells = set()
waypoints_on = False
waypoint_path = None
waypoint_mesh = Entity(color=color.rgba(0.4, 0.9, 1, 0.65), enabled=False)

obstacle_entity = create_obstacle()
threat_entity = create_threat()
obstacle_entity.enabled = False
threat_entity.enabled = False

# Jammer: visual ab logic wali position/radius se match karta hai (jammer.py)
jammer_zone = create_jammer_zone()
jammer_zone.enabled = False
jammer_zone.render_queue = 1
jammer_level = Text(
    text='JAMMER ZONE',
    position=(0, 0.6, 0),
    scale=5,
    color=color.red,
    origin=(0, 0),
    parent=jammer_zone,
    billboard=True,
)
spectrum = SpectrumEnvironment()   # RF link budget + FHSS + jammer (jammer.active = 'J' key)
sim_time = 0.0
nav_stats = {'mean_err': 0.0, 'max_err': 0.0, 'gnss': 0, 'denied': 0, 'jammed': 0}
show_nav_ghosts = False

network = NetworkEmulator()          # PRIMARY mesh-comms emulation (mesh_comms.py does not exist; sync primitives live in network_emulation.py)

# ------------------------------------------------
# Swarm spawn
# ------------------------------------------------
drones = [Drone(i, swarm_size=SWARM_SIZE) for i in range(SWARM_SIZE)]
for drone in drones:
    drone.takeoff_enabled = False
boids.set_arena(GROUND_SIZE)         # soft-wall + hard-bounce use the same arena edge (config.GROUND_SIZE scales with SWARM_SIZE)
px4_shadow = PX4Shadow(drones[0])
mission_start_time = pytime.time()
last_known_elapsed = 0.0
wind = WindField()

# ------------------------------------------------
# State
# ------------------------------------------------
current_mode = 'A'           # 'A' = collective, 'B' = individual
obstacle_on = False
threat_state = 'off'
scenarios = ScenarioController()
hybrid_nav = HybridNavigation()
notification_until = 0.0

sync_timer = 0
dag_nodes = 0
dag_status = "VALID"

# ------------------------------------------------
# HUD
# ------------------------------------------------
mode_label = Text(text="MODE A — Collective Brain (Boids)", position=(-0.85, 0.45), scale=1.3, color=color.cyan)
info_label = Text(
    text="M Mode | 1-3 Sector Formation | E Nav error | C Camera | P Proof",
    position=(-0.85, 0.40), scale=0.7, color=color.white,
)
fkeys_label = Text(
    text="\n".join(legend_lines()),
    position=(-0.85, -0.46), scale=0.55, color=color.yellow,
)
count_label = Text(text=f"Active Drones: {len(drones)}", position=(-0.85, 0.36), scale=0.8, color=color.light_gray)
ledger_label = Text(text="Mesh Ledger: syncing...", position=(-0.85, 0.28), scale=0.75, color=color.lime)
network_label = Text(text="Network: 100% reliable", position=(-0.85, 0.24), scale=0.75, color=color.orange)
security_label = Text(text="Compromised Units: 0", position=(-0.85, 0.20), scale=0.75, color=color.red)
rf_label = Text(text="RF: -", position=(-0.85, 0.16), scale=0.75, color=color.azure)
nav_label = Text(text="NAV: -", position=(-0.85, 0.12), scale=0.75, color=color.yellow)
ops_label = Text(text="", position=(-0.85, 0.06), scale=0.7, color=color.lime)     # v3 ops HUD (F1-F9)
emergency_card = Text(text='', position=(0.14, 0.16), scale=0.9, color=color.orange, background=True, enabled=False)
proof_label = Text(text="", position=(0.15, 0.34), scale=0.75, color=color.white, background=True)
proof_label.enabled = False
notification_label = Text(text="", position=(0, -0.32, 0), origin=(0, 0), scale=1.05, color=color.yellow, background=True)
sector_banner = Text(text="", position=(0, 0.48), origin=(0, 0.5), scale=1, color=color.white, background=True)
test_banner = Text(text="", position=(0, 0.445), origin=(0, 0.5), scale=1.24, color=color.orange, background=True)
mission_banner = Text(text="", position=(0, 0.404), origin=(0, 0.5), scale=0.80, color=color.cyan, background=True)
action_banner = Text(text="", position=(0, 0.374), origin=(0, 0.5), scale=0.80, color=color.white, background=True)
cognitive_banner = Text(text="", position=(0, 0.344), origin=(0, 0.5), scale=0.74, color=color.lime, background=True)
scenario_leds = {}
nav_leds = {}

# live comm-links: ab ek hi Mesh entity (pehle har link ke liye alag Entity banti/destroy hoti thi)
comm_mesh_entity = Entity(color=color.rgba(0, 1, 100 / 255, 0.47))
comm_mesh_entity.enabled = False
nav_ghost_entity = Entity(color=color.rgba(1, 1, 0, 0.8))   # true -> believed position lines ('E' key)
nav_ghost_entity.enabled = False


def _camera_follow(dt):
    """Smoothly move the camera to ops.frame_request = (cx, cz, h): F1/F9/C keys frame the whole mission area
    (before: fixed camera, so the swarm drifted into a screen corner)."""
    req = ops.frame_request
    if req is None:
        return
    cx, cz, h = req
    k = min(1.0, dt * 4.0)
    tgt_local = Vec3(0, h, -h * 0.64)
    editor_cam.position = editor_cam.position + (Vec3(cx, 0, cz) - editor_cam.position) * k
    camera.position = camera.position + (tgt_local - camera.position) * k
    camera.rotation_x = camera.rotation_x + (55 - camera.rotation_x) * k
    if (Vec3(cx, 0, cz) - editor_cam.position).length() < 0.05 and (tgt_local - camera.position).length() < 0.05:
        ops.frame_request = None


def show_notification(message):
    global notification_until
    notification_label.text = message
    notification_until = pytime.monotonic() + 2.5


def sync_and_learn(drone_a, drone_b):
    sync_dags(drone_a, drone_b)
    if getattr(drone_a, "adaptive_agent", None) is not None and getattr(drone_b, "adaptive_agent", None) is not None:
        drone_a.adaptive_agent.federate(drone_b.adaptive_agent, blend=0.3)


def log_mission_event(event):
    """Mission event ko ek healthy udte drone ke DAG mein likho — mesh sync se baaki swarm
    tak failta hai. (Pehle DAG mein genesis ke alawa kuch likha hi nahi jaata tha.)"""
    candidates = [d for d in drones if d.state == 'flying' and not d.compromised]
    if candidates:
        random.choice(candidates).dag.add_event(event)


def mark_compromised(d):
    d.compromised = True
    d.color = color.rgba(1, 0, 0, 1)
    d.scale = (0.6, 0.25, 0.9)


def run_integrity_checks():
    """Sync tick pe chalta hai (har frame nahi): DAG hash-validation + quarantine visuals."""
    global dag_nodes, dag_status
    for d in drones:
        if not d.compromised and not d.dag.validate_full_dag():
            mark_compromised(d)
        elif d.compromised:
            mark_compromised(d)   # quarantine (sync se aaya) ho ya local tamper — visual consistent rakho
    healthy = [d for d in drones if not d.compromised] or drones
    largest = max(healthy, key=lambda d: d.dag.size())
    dag_nodes = largest.dag.size()
    dag_status = "VALID" if largest.dag.validate_full_dag() else "TAMPERED"


def compute_links(t):
    """Comms-up drone pairs. Ab sirf distance nahi: neighbour-discovery range (COMMS_RADIUS) AUR
    RF link (current hop channel pe SINR, jammer ke saath) dono up hone chahiye — jammed drone
    ka comms band ho jaata hai."""
    links = []
    n = len(drones)
    for i in range(n):
        for j in range(i + 1, n):
            a, b = drones[i], drones[j]
            if (a.position - b.position).length() < COMMS_RADIUS and spectrum.link_up(a.position, b.position, t):
                links.append((i, j))
    return links


def link_still_up(a, b):
    return spectrum.link_up(a.position, b.position, sim_time)


def draw_nav_ghosts():
    if not show_nav_ghosts:
        nav_ghost_entity.enabled = False
        return
    verts = []
    for d in drones:
        if d.state == 'flying' and d.nav_error > 0.3:
            verts.append(d.position)
            verts.append(nav_pos(d))
    if not verts:
        nav_ghost_entity.enabled = False
        return
    nav_ghost_entity.model = Mesh(vertices=verts, mode='line', thickness=3)
    nav_ghost_entity.enabled = True


def draw_links(links):
    if not links:
        comm_mesh_entity.enabled = False
        return
    verts = []
    for i, j in links:
        verts.append(drones[i].position)
        verts.append(drones[j].position)
    comm_mesh_entity.model = Mesh(vertices=verts, mode='line', thickness=2)
    comm_mesh_entity.enabled = True


# ------------------------------------------------
# Main update loop
# ------------------------------------------------
def _ops_threat_visual(pos):
    if threat_state != 'off':
        return
    if pos is None:
        threat_entity.enabled = False
    else:
        threat_entity.enabled = True
        threat_entity.position = Vec3(pos[0], 1, pos[1])


def _ops_marker(pos, kind='', scenario=None):
    from evidence import CRITICAL_KINDS
    m = Entity(model='cube', color=color.red if kind in CRITICAL_KINDS else color.orange,
               scale=0.6, position=Vec3(pos[0], 0.3, pos[1]))
    if scenario is not None:
        scenario.cleanup.callback(destroy, m)
    if kind:                                   # floating label; kuch fail ho to marker phir bhi dikhta rahe
        try:
            Text(text=kind.replace('_', ' '), parent=m, y=3, scale=10, billboard=True, origin=(0, 0), color=color.white)
        except Exception:
            pass


def _ops_on_kill(victim, scenario=None):
    network.drop_drone(victim)
    if victim in drones:
        drones.remove(victim)
    count_label.text = f"Active Drones: {len(drones)}"
    if scenario is None:
        destroy(victim)
        return
    victim.color = color.red
    victim.label.text = f"D{victim.id} | FAILED"
    scenario.cleanup.callback(destroy, victim)

    def descend(dt):
        victim.y = max(0.3, victim.y - config.LANDING_SPEED * dt)
        if not ops.active:
            scenario.action = f"D{victim.id} failed - remaining aircraft continue autonomous scan"
            return
        detected = str(victim.id) in ops.engine.metrics['lost_detect']
        scenario.action = (f"D{victim.id} loss detected - peers are reallocating unfinished tasks"
                           if detected else f"D{victim.id} failed - waiting for peer loss detection")

    scenario.targets = lambda: (victim,)
    scenario.tint = (1.0, 0.2, 0.15)
    scenario.update_visuals.append(descend)


ops = OpsOverlay(drones, show_notification, log_mission_event, hud_label=ops_label,
                 threat_visual=_ops_threat_visual, spawn_marker=_ops_marker, on_kill=_ops_on_kill,
                 key_legend_label=fkeys_label, preferred_profile='CIVILIAN')

def _own_entity(scenario, **kwargs):
    entity = Entity(**kwargs)
    scenario.cleanup.callback(destroy, entity)
    return entity


def _flying():
    return [d for d in drones if d.state == 'flying' and not d.compromised]


def _clear_obstacle():
    global obstacle_on
    obstacle_on = obstacle_entity.enabled = False


def _clear_manual_threat():
    global threat_state
    threat_state = 'off'
    threat_entity.enabled = False


def _test_gust():
    return Vec3(2.1 * math.cos(sim_time), 1.3 * math.sin(sim_time * 3), 2.1 * math.sin(sim_time))


def _activate_scenario(scenario):
    global obstacle_on, threat_state
    key = scenario.key
    scenario.targets = _flying
    if key in ('j', 'u'):
        jam = spectrum.jammer
        if key == 'u':
            jam.mode = JAMMER_MODES[(JAMMER_MODES.index(jam.mode) + 1) % len(JAMMER_MODES)]
        spectrum.jammer_active = jammer_zone.enabled = True
        scenario.cleanup.callback(setattr, spectrum, 'jammer_active', False)
        scenario.cleanup.callback(setattr, jammer_zone, 'enabled', False)
        flying = _flying()
        if key == 'j' and flying:
            inject_forged_event(random.choice(flying))
        log_mission_event("JAMMER_DETECTED")
        scenario.targets = lambda: (d for d in drones if d.state == 'flying' and d.gnss_jammed)
        scenario.live_action = lambda: (
            f"{jam.mode.upper()} - {sum(1 for _ in scenario.targets())} GPS-denied aircraft "
            "on dead reckoning and available mesh links"
        )
    elif key == 'f':
        flying = _flying()
        if not flying:
            show_notification("F - GNSS spoof test needs a flying aircraft")
            return False
        ops._ensure()
        target = flying[0]
        original = getattr(target, 'gnss_spoof', None)
        offset = Vec3(4, 0, 4)
        target.gnss_spoof = offset
        scenario.cleanup.callback(setattr, target, 'gnss_spoof', original)
        wave = _own_entity(scenario, model='sphere', color=color.rgba(0.8, 0.3, 1.0, 0.28))
        scenario.targets = lambda: (target,)

        def draw_wave(dt):
            wave.position = target.position + offset
            wave.scale = 1.5 + 0.55 * math.sin(sim_time * 5)
            scenario.tint = (1.0, 0.35, 0.44) if target.nav.guard.suspect else (0.8, 0.4, 1.0)

        scenario.update_visuals.append(draw_wave)
        def spoof_status():
            if not gnss_available(target, spectrum):
                return f"D{target.id} - onboard navigation active, GNSS sample unavailable"
            reaction = ("GNSS isolated by sensor cross-check" if target.nav.guard.suspect
                        else "simulated fix under sensor cross-check")
            return f"D{target.id} - {reaction}"

        scenario.live_action = spoof_status
    elif key == 'o':
        obstacle_on = obstacle_entity.enabled = True
        scenario.cleanup.callback(_clear_obstacle)
        pos = Vec3(*OBSTACLE_POSITION)
        flying = _flying()
        if flying:
            drone = flying[0]
            ahead = drone.position + Vec3(drone.velocity.x, 0, drone.velocity.z) * 2.4
            limit = GROUND_SIZE / 2 - config.OBSTACLE_RADIUS - 2
            pos = Vec3(max(-limit, min(limit, ahead.x)), ahead.y, max(-limit, min(limit, ahead.z)))
        scenario.update_visuals.append(
            lambda dt: setattr(obstacle_entity, 'position', pos + Vec3(math.sin(sim_time) * 1.5, 0, 0))
        )
        scenario.targets = lambda: (
            d for d in _flying()
            if 0 < (nav_pos(d) - obstacle_entity.position).length() < config.OBSTACLE_RADIUS + 1.5
        )
        scenario.live_action = lambda: (
            f"Moving obstacle - avoidance active near {sum(1 for _ in scenario.targets())} aircraft"
        )
        log_mission_event("OBSTACLE_ON")
    elif key in ('t', 'y'):
        threat_state = 'flee' if key == 't' else 'surround'
        threat_entity.position = Vec3(*THREAT_POSITION)
        threat_entity.enabled = True
        scenario.cleanup.callback(_clear_manual_threat)
        scenario.action = f"Aircraft steering in {threat_state} mode"
        log_mission_event(f"THREAT_{threat_state.upper()}")
    elif key == '5':
        gust_marker = _own_entity(scenario, color=color.rgba(0.35, 0.85, 1, 0.85))

        def draw_wind(dt):
            force = _test_gust()
            vertices = []
            for x in (-8, 0, 8):
                start = Vec3(x, 3, 0)
                vertices.extend((start, start + force * 1.4))
            gust_marker.model = _line_segments(vertices, 3)

        scenario.update_visuals.append(draw_wind)
        scenario.live_action = lambda: f"Simulated gust {_test_gust().length():.1f} m/s^2 - 6DoF altitude hold active"
    elif key == 'g':
        for drone in drones:
            scenario.cleanup.callback(setattr, drone, 'gnss_denied', drone.gnss_denied)
            drone.gnss_denied = True
        scenario.action = "GNSS manually denied - onboard dead reckoning and available peer ranging"
        log_mission_event("GNSS_DENIED_ON")
    elif key == 'k':
        return ops.kill_random(scenario)
    else:
        if not ops.key(key, scenario):
            return False
        scenario.action = notification_label.text
        if key in ('a', 'n', 'w'):
            _show_sector_action(scenario)
        elif key in ('f2', 'q', 'v', 'i', 'f7'):
            scenario.live_action = _live_link_action
    return True


def _live_link_action():
    eng = ops.engine
    if eng.cut_gps_all:
        cut = "GPS cut" if eng.ground_link_up else "GPS and ground link cut"
        return f"{cut} - dead reckoning and available peer ranging"
    if not eng.ground_link_available:
        autonomy = sum(getattr(d, 'autonomy_mode', None) == 'EDGE_AUTONOMOUS' for d in drones)
        return f"Ground link cut - {autonomy} edge-autonomous aircraft"
    return f"{eng.online_mode} - {'gateway active' if eng.online else 'local mesh'}, TDMA {'on' if ops.mesh_tdma_enabled else 'off'}"


def _line_segments(vertices, thickness):
    return Mesh(vertices=vertices, triangles=[(i, i + 1) for i in range(0, len(vertices), 2)],
                mode='line', thickness=thickness)


def _show_sector_action(scenario):
    result = ops._last_sector_result
    scenario.targets = lambda: ()
    if scenario.key == 'w':
        ids = set(result.values()) if isinstance(result, dict) else {node for pair in result for node in pair}
        scenario.targets = lambda: (d for d in drones if str(d.id) in ids)
        return
    if isinstance(result, dict):
        scout = result.get('lead_scout')
        scenario.targets = lambda: (d for d in drones if str(d.id) == scout)
        route = result.get('route', ())
        lines = [(Vec3(*a), Vec3(*b)) for a, b in zip(route, route[1:])]
    else:
        paths = result if scenario.key == 'a' else (result,)
        lines = []
        for path in paths:
            points = [Vec3(x, 0.22, z) for x, z in path]
            lines.extend(zip(points, points[1:] + points[:1]))
        if lines:
            scenario.targets = _flying
    if lines:
        _own_entity(scenario, model=_line_segments([p for line in lines for p in line], 3),
                    color=color.orange)


def _render_scenario():
    scenario = scenarios.active_scenario
    targets = {d.id: d for d in scenario.targets()} if scenario else {}
    for drone_id in scenario_leds.keys() - targets.keys():
        destroy(scenario_leds.pop(drone_id))
    for drone_id, drone in targets.items():
        if drone_id not in scenario_leds:
            scenario_leds[drone_id] = Entity(model='sphere', scale=0.2, unlit=True)
        led = scenario_leds[drone_id]
        led.position = drone.position + Vec3(0, 0.4, 0)
        led.color = color.rgba(*scenario.tint, 1)
    _render_navigation()
    selected = ops._current_spec()
    sector_banner.text = f"SECTOR: {selected.title}" if selected else "SECTOR: Free flight"
    if ops.active and selected and ops.launched_plugin != selected.id:
        launched = ops._plugin_specs.get(ops.launched_plugin)
        if launched:
            sector_banner.text = f"SECTOR: {launched.title} | Preview: {selected.title}"
    sector_banner.text = f"PROFILE: {ops.profile_name.upper()} | {sector_banner.text}"
    life = ops.lifecycle
    formation = life.formation if life.mission is not None and life.phase != 'Manual Flight' else ops.selected_formation()
    phase = life.phase
    if phase in ('Autonomous Patrol', 'Auto RTL', 'Landed') and life.progress:
        phase += f" ({life.progress:.0%})"
    name = formation.name if formation else "Free flight"
    mission_banner.text = f"FORMATION: {name} | PHASE: {phase} | NAV: {hybrid_nav.label(ops.engine)}"
    if scenario:
        status = scenario.live_action() if scenario.live_action else scenario.action
        if scenario.key == 'f10':
            test_banner.text = status
            action_banner.text = scenario.action
        else:
            test_banner.text = f"ACTIVE TEST: {scenario.name.upper()}"
            action_banner.text = status
    else:
        test_banner.text = "NORMAL AUTONOMOUS SCAN"
        returning = sum(d.state in ('rth', 'landing') for d in drones)
        if phase == 'Ready' and not ops.active:
            action_banner.text = "Select a formation and start the mission"
        elif returning:
            action_banner.text = f"{returning} aircraft returning or landing"
        elif ops.active and ops.engine.workflow is not None and ops.engine.workflow.status:
            action_banner.text = ops.engine.workflow.status
        else:
            action_banner.text = "Coverage tracking active"
    controls.x = window.aspect_ratio / 2 - 0.11
    cognitive_banner.text = ops.cognitive_status()



def _render_navigation():
    current = {d.id: d for d in drones if d.state in AIRBORNE_STATES}
    for drone_id in nav_leds.keys() - current.keys():
        destroy(nav_leds.pop(drone_id))
    for drone_id, drone in current.items():
        if drone_id not in nav_leds:
            nav_leds[drone_id] = Entity(model='cube', scale=(0.24, 0.06, 0.12), unlit=True)
        marker = nav_leds[drone_id]
        marker.position = drone.position + Vec3(0, -0.23, 0)
        guard = getattr(drone.nav, 'guard', None)
        offline = not gnss_available(drone, spectrum) or (guard is not None and guard.suspect)
        marker.color = color.orange if offline else color.cyan


def _highlight_controls():
    scenario = scenarios.active_scenario
    for key, button in scenario_buttons.items():
        button.color = color.rgba(0.44, 0.26, 0.12, 1) if scenario and key == scenario.key else control_color


def _render_waypoints():
    global waypoint_path
    if not waypoints_on or not ops.engine:
        waypoint_mesh.enabled = False
        return
    if ops.engine.workflow is not None:
        paths = ops.engine.workflow.paths()
    else:
        agent = next((a for a in ops.engine.agents.values() if a.mission and a.d.state != 'destroyed'), None)
        paths = tuple(tuple((x, 0.11, z) for x, z in task.waypoints)
                      for task in agent.tasks.values() if task.waypoints) if agent else ()
    if paths != waypoint_path:
        vertices = [
            Vec3(*point)
            for path in paths for segment in zip(path, path[1:]) for point in segment
        ]
        if vertices:
            waypoint_mesh.model = _line_segments(vertices, 2)
        waypoint_path = paths
    waypoint_mesh.enabled = any(len(path) > 1 for path in paths)


def _apply_scenario_steering(drone, index):
    if obstacle_on:
        avoid_obstacle(drone, obstacle_entity.position)
    if threat_state == 'flee':
        flee_threat(drone, Vec3(*THREAT_POSITION))
    elif threat_state == 'surround':
        surround_threat(drone, Vec3(*THREAT_POSITION), index, len(drones))


gcs_telemetry = None
if os.environ.get('SWARMOS_GCS_URL'):
    from gcs_dashboard.publisher import TelemetryPublisher

    gcs_telemetry = TelemetryPublisher(os.environ['SWARMOS_GCS_URL'])


FAILURE_CONTROLS = {'insert': CAPTURE_TAMPER, 'end': ENTANGLED_STALL, 'delete': FREEFALL_MOTOR_FAIL}


def _render_emergencies():
    delivered = ops.engine.blackbox.delivered if ops.engine is not None else {}
    emergency_card.enabled = bool(delivered)
    if not delivered:
        return
    recent = list(delivered.values())[-2:]
    lines = [f"GCS EMERGENCY ALERT  [{len(delivered)} received]"]
    for alert in reversed(recent):
        x, y, z = alert['vio_xyz']
        gps = alert['gps']
        gps_label = 'GPS' if alert['gps_reference'] == 'mission' else 'SIM GPS'
        location = f"{gps_label} {gps[0]:.7f}, {gps[1]:.7f}" if gps else "GPS unavailable"
        lines.extend((
            f"D{alert['drone']}  {alert['cause']}  |  Battery {alert['battery_pct']:.1f}%",
            f"Frame captured [{alert['frame']}] via D{alert['relay']}",
            f"{location}  |  VIO {x:.2f}, {y:.2f}, {z:.2f} m",
        ))
    text = "\n".join(lines)
    if emergency_card.text != text:
        emergency_card.text = text


def update():
    global sync_timer, last_known_elapsed, sim_time, nav_stats

    dt = min(time.dt, MAX_SIM_DT)     # frame-hitch pe physics/filters explode na karein
    sim_time += dt
    _camera_follow(dt)
    wind.update(dt, WIND_CHANGE_INTERVAL)
    wind_force = wind.get_force()
    scenario = scenarios.active_scenario
    hybrid_nav.refresh(drones, ops.engine, spectrum, scenario, dt)
    gust_test = scenario is not None and scenario.key == '5'
    if gust_test:
        wind_force += _test_gust()
    if scenario:
        for update_visual in scenario.update_visuals:
            update_visual(dt)
    if pytime.monotonic() > notification_until:
        notification_label.text = ""
    if threat_state != 'off':
        pulse = abs(math.sin(pytime.time() * 5))
        threat_entity.scale = 1.2 + pulse * 0.4

    ops.service_flight_queues(dt)
    if ops.engine is not None:
        ops.engine.blackbox.rf_link = link_still_up
        ops.engine.blackbox.gps_available = lambda drone: gnss_available(drone, spectrum)
        if not ops.active:
            ops.engine.step_idle(dt)
    if ops.active:
        obstacle_geometry = ((tuple(obstacle_entity.position), config.OBSTACLE_RADIUS),) if obstacle_on else ()
        transit = ops.pre(dt, service_queues=False, obstacles=obstacle_geometry)
        for idx, d in enumerate(drones):
            _, d.perception_status = ops.drone_cognition(d.id)
            if ops.engine.blackbox.controls(d):
                continue
            if d.state == 'flying':
                if d.id in transit:
                    d.velocity = transit[d.id]
                _apply_scenario_steering(d, idx)
                boids.safety_pass(d, drones)          # guard every flying drone, not only those in transit
            d.move(dt, wind_force, peers=drones)
    else:
        for idx, d in enumerate(drones):
            d.perception_status = ''
            if ops.engine is not None and ops.engine.blackbox.controls(d):
                continue
            if d.state != 'flying':
                d.move(dt, wind_force, peers=drones)
                continue

            if current_mode == 'A':
                apply_boids_rules(d, drones)
                apply_stigmergy_avoidance(d, heatmap_visits, heatmap_cell_size, GRID_RESOLUTION)
                boids.safety_pass(d, drones)         # final separation guard AFTER stigmergy (it changes velocity)
                if not d.compromised:
                    d.color = color.rgba(*MODE_A_COLOR)
            else:
                # Mode B: SINGLE planner = adaptive Q-learning agent (random-walk mode_b ab nahi)
                threat_pos_vec = Vec3(*THREAT_POSITION) if threat_state != 'off' else None
                obstacle_pos_vec = obstacle_entity.position if obstacle_on else None

                believed = nav_pos(d)
                cell = cell_index(believed.x, believed.z, heatmap_cell_size)
                visited_new = cell is not None and heatmap_visits.get(cell, 0) < 0.5

                apply_rl_behavior(
                    d, threat_pos_vec, obstacle_pos_vec,
                    threat_state != 'off', obstacle_on, visited_new,
                    all_drones=drones, dt=dt,
                )
                if not d.compromised:
                    d.color = color.rgba(*MODE_B_COLOR)

            _apply_scenario_steering(d, idx)

            d.move(dt, wind_force)

    # --- Coverage / stigmergy: visits hamesha record hote hain (display ON ho ya OFF),
    #     aur pheromone ki tarah decay hote hain ---
    for d in drones:
        if d.state == 'flying':
            cell = record_visit(d.position, heatmap_visits, heatmap_cell_size)
            if cell is not None:
                covered_cells.add(cell)
    decay_visits(heatmap_visits, dt, HEATMAP_DECAY_PER_SEC)
    if heatmap_on:
        render_heatmap(heatmap_cells, heatmap_visits, covered_cells)
    _render_waypoints()

    # --- Mesh links (RF-aware) -> navigation -> signal ---
    links = compute_links(sim_time)
    draw_links(links)

    nav_stats = update_swarm_navigation(drones, dt, links, spectrum)
    if drones:
        if px4_shadow.drone not in drones:
            px4_shadow.bind(drones[0])
        px4_shadow.step(dt, gnss_ok=gnss_available(drones[0], spectrum))
    if ops.active:
        ops.post(dt)
    else:
        ops.lifecycle.post(drones)
        if ops.engine is not None and (hybrid_nav.offline or scenario and scenario.key in ('v', 'f2', 'i', 'f7', 's')):
            ops.update_standby_telemetry(dt)
    draw_nav_ghosts()

    for d in drones:
        if d.state in ('takeoff', 'flying', 'rth', 'landing'):
            update_signal(d, dt, spectrum, sim_time, rth_on_loss=False)
        drain_battery(d, dt, BATTERY_DRAIN_RATE)
        if d.battery <= BATTERY_LOW_THRESHOLD and d.state == 'flying':
            d.start_rth()

    if gcs_telemetry is not None and (ops.engine is None or ops.engine.ground_link_available) and not hybrid_nav.offline:
        default_mode = (
            'LINK_ACTIVE' if ops.engine is None or ops.engine.ground_link_available
            else 'EDGE_AUTONOMOUS'
        )
        gcs_telemetry.submit(drones, default_mode)
    if gcs_telemetry is not None and ops.engine is not None and ops.engine.blackbox.delivered:
        gcs_telemetry.submit_emergencies(ops.engine.blackbox.delivered.values())

    sync_timer += 1
    if sync_timer >= SYNC_INTERVAL:
        sync_timer = 0
        for i, j in links:
            per = spectrum.link_per(drones[i].position, drones[j].position, sim_time)
            loss = 1.0 - (1.0 - PACKET_LOSS_CHANCE) * (1.0 - per)     # base loss + RF (SINR) loss
            network.request_sync(
                drones[i], drones[j],
                NETWORK_LATENCY_MIN, NETWORK_LATENCY_MAX, loss,
            )
        run_integrity_checks()

    # BUGFIX: ye pehle update() se bahar tha, isliye kabhi chalta hi nahi tha
    network.process(sync_and_learn, link_ok=link_still_up)

    # --- HUD ---
    if any(d.state == 'flying' for d in drones):
        last_known_elapsed = round(pytime.time() - mission_start_time, 1)
    ledger_label.text = f"DAG Ledger: {dag_nodes} nodes | Status: {dag_status} | T+{last_known_elapsed}s"
    network_label.text = f"Network: {network.get_reliability_percent()}% reliable | Pending: {len(network.pending)}"
    security_label.text = f"Compromised Units: {sum(1 for d in drones if d.compromised)}"
    jam = spectrum.jammer
    rf_label.text = (
        f"RF: hop ch{spectrum.hop_channel(sim_time)} | blacklist {spectrum.blacklisted(sim_time)} | "
        f"jammer {'ON ' + jam.mode.upper() if jam.active else 'OFF'} | links up {len(links)}"
    )
    nav_label.text = (
        f"NAV: err mean {nav_stats['mean_err']:.2f}m max {nav_stats['max_err']:.2f}m | "
        f"GNSS {nav_stats['gnss']}/{len(drones)} (jammed {nav_stats['jammed']}) | " + (px4_shadow.label() if drones else "")
        + "\nNavigation lights: cyan GPS | amber onboard"
    )
    _render_scenario()
    _render_emergencies()


FORMATION_KEYS = ('1', '2', '3', '4')


def _sector_simulation_test():
    spec = ops._current_spec()
    if spec and spec.group.upper() == ops.profile:
        return spec.extra.get('simulation_test')
    return None


def dispatch_control(key):
    global current_mode, heatmap_on, waypoints_on, show_nav_ghosts
    if key in FAILURE_CONTROLS:
        engine = ops._ensure()
        target = next((drone for drone in drones
                       if drone.state == 'flying' and not engine.blackbox.controls(drone)), None)
        if target is not None and engine.blackbox.inject(target, FAILURE_CONTROLS[key]):
            show_notification(f"Simulated {FAILURE_CONTROLS[key]} on D{target.id}")
        else:
            show_notification("No eligible flying aircraft for the failure test")
        return
    simulation_test = _sector_simulation_test() if key == 'f10' else None
    if simulation_test or key in SCENARIO_NAMES:
        name, activate = simulation_test or (SCENARIO_NAMES[key], _activate_scenario)
        scenarios.toggle(key, name, activate)
        scenario = scenarios.active_scenario
        if scenario:
            for update_visual in scenario.update_visuals:
                update_visual(0.0)
        hybrid_nav.refresh(drones, ops.engine, spectrum, scenarios.active_scenario)
        _highlight_controls()
        _render_scenario()
        return

    if key in ('f5', 'f9', 'x', 'z', 'l', 'r', 'm'):
        scenarios.clear()
        hybrid_nav.refresh(drones, ops.engine, spectrum, None)
        _highlight_controls()
    if key == 'f1':
        ops.start_autonomous(hybrid_nav.offline)
    elif key == '7':
        hybrid_nav.manual_offline = not hybrid_nav.manual_offline
        hybrid_nav.refresh(drones, ops.engine, spectrum, scenarios.active_scenario)
        hybrid_button.text = "Hybrid: Offline [7]" if hybrid_nav.manual_offline else "Hybrid: Auto [7]"
    elif key == '8':
        swarm_mode_button.text = f"{ops.toggle_swarm_mode().value} [8]"
    elif key == '9':
        if ops.switch_profile(scenarios.clear):
            hybrid_nav.reset_outages()
            hybrid_nav.refresh(drones, ops.engine, spectrum, None)
            _highlight_controls()
            _refresh_context_buttons()
            _render_waypoints()
            if proof_label.enabled:
                proof_label.text = "\n".join(ops.proof_lines())
    elif key == 'r':
        ops.stop_for_operator_return()
        ops.request_staggered_rth()
    elif key == 'f5':
        ops.stop_for_operator_return()
        ops.key(key)
    elif ops.key(key):
        if proof_label.enabled:
            proof_label.text = "\n".join(ops.proof_lines())
        _refresh_context_buttons()
    elif key == 'p':
        proof_label.enabled = not proof_label.enabled
        if proof_label.enabled:
            proof_label.text = "\n".join(ops.proof_lines())
    elif key == 'c':
        ops.request_frame()
        show_notification("Camera reframed on the arena")
    elif key == 'm':
        ops.stop()
        if current_mode == 'A':
            current_mode = 'B'
            mode_label.text = "MODE B - Individual Brain"
            mode_label.color = color.orange
        else:
            current_mode = 'A'
            mode_label.text = "MODE A - Collective Brain"
            mode_label.color = color.cyan
        log_mission_event(f"MODE_SWITCH_{current_mode}")
    elif key in FORMATION_KEYS:
        if ops.select_formation(FORMATION_KEYS.index(key)):
            _refresh_context_buttons()
        else:
            show_notification("Formation slot unavailable in this sector")
    elif key == 'h':
        heatmap_on = not heatmap_on
        coverage_button.text = "Coverage: ON [H]" if heatmap_on else "Coverage: OFF [H]"
        if heatmap_on:
            render_heatmap(heatmap_cells, heatmap_visits, covered_cells)
        else:
            for row in heatmap_cells:
                for cell in row:
                    cell.color = color.rgba(0, 0, 0, 0)
    elif key == '6':
        waypoints_on = not waypoints_on
        waypoint_button.text = "Waypoints: ON [6]" if waypoints_on else "Waypoints: OFF [6]"
        _render_waypoints()
    elif key == 'l':
        ops.stop_for_operator_return()
        ops.cancel_takeoff_queue()
        for d in drones:
            d.start_landing()
        show_notification("Landing sequence initiated")
        log_mission_event("LANDING_SEQUENCE")
    elif key == 'e':
        show_nav_ghosts = not show_nav_ghosts
        show_notification(f"Navigation error lines {'ON' if show_nav_ghosts else 'OFF'}")
    _render_scenario()


def input(key):
    if any(held_keys[modifier] for modifier in ('control', 'shift', 'alt')):
        return
    if held_keys['right mouse'] and key in ('a', 'w', 's', 'd', 'q', 'e'):
        return
    dispatch_control(key)


control_color = color.rgba(0.11, 0.18, 0.25, 1)
controls = Entity(parent=camera.ui, position=(window.aspect_ratio / 2 - 0.11, 0.33, 0))
test_panel = Entity(parent=controls, enabled=False)


def _button(label, key, parent, x, y, width=0.2, text_size=0.74):
    return Button(parent=parent, text=label, position=(x, y, 0), scale=(width, 0.035),
                  color=control_color, text_size=text_size, on_click=lambda: dispatch_control(key))


start_button = _button("Start / Upload [F1]", 'f1', controls, 0, 0.044)
profile_button = _button("", '9', controls, 0, 0.086)
swarm_mode_button = _button(f"{ops.swarm_mode.value} [8]", '8', controls, -0.271, 0.044, width=0.315, text_size=0.65)
coverage_button = _button("Coverage: ON [H]", 'h', controls, 0, 0)
waypoint_button = _button("Waypoints: OFF [6]", '6', controls, 0, -0.042)
hybrid_button = _button("Hybrid: Auto [7]", '7', controls, 0, -0.084)
panel_button = Button(parent=controls, text="Controls", position=(0, -0.126, 0), scale=(0.2, 0.035),
                      color=control_color, text_size=0.74,
                      on_click=lambda: setattr(test_panel, 'enabled', not test_panel.enabled))

formation_buttons = [
    _button("", key, controls, -0.271, -0.042 * i, width=0.315, text_size=0.69)
    for i, key in enumerate(FORMATION_KEYS[:3])
]
scenario_buttons = {}
panel_labels = {
    'f2': 'GPS + link cut', 'f3': 'Simulated contact', 'f4': 'Loss / trust test', 'f6': 'Fleet battery rotation',
    'f7': 'Gateway mode', 'f8': 'Sector anomaly', 't': 'Threat flee', 'y': 'Threat surround',
    'k': 'Drone failure', 'j': 'RF jammer', 'u': 'Jammer type', 'g': 'GNSS denied', 'i': 'Offline mesh',
    'q': 'GPS dropout', 'v': 'Ground link cut', 's': 'Reserve join', 'd': 'Vehicle profile', 'b': 'Battery relay',
    'o': 'Moving obstacle', 'f': 'GNSS spoofing', '5': 'Wind / turbulence',
}
for index, key in enumerate(SCENARIO_NAMES):
    row, col = divmod(index, 2)
    scenario_buttons[key] = _button(f"{panel_labels.get(key, SCENARIO_NAMES[key])} [{key.upper()}]", key,
                                    test_panel, -0.207 * col, -0.174 - 0.040 * row)

for index, (key, label) in enumerate((('l', "Land"), ('f5', "Return home"), ('r', "Staggered return"),
                                      ('x', "Previous sector"), ('z', "Next sector"))):
    row, col = divmod(index, 2)
    _button(f"{label} [{key.upper()}]", key, test_panel, -0.207 * col, -0.674 - 0.04 * row)
scenario_buttons['f10'] = _button("", 'f10', test_panel, -0.207, -0.754)
mode_a1_button = Button(
    parent=controls,
    text="Mode A1: Perimeter Track Hunter",
    position=(-0.271, -0.168, 0),
    scale=(0.315, 0.035),
    color=control_color,
    text_size=0.60,
    on_click=lambda: ops.toggle_mode_a1(),
)
mode_a2_button = Button(
    parent=controls,
    text="Mode A2: One-Way 360° Mission",
    position=(-0.271, -0.210, 0),
    scale=(0.315, 0.035),
    color=control_color,
    text_size=0.60,
    on_click=lambda: ops.toggle_mode_a2(),
)


def _refresh_context_buttons():
    profile_button.text = f"Profile: {ops.profile_name} [9]" if ops.can_switch_profile else f"Profile: {ops.profile_name}"
    profile_button.ignore = not ops.can_switch_profile
    spec = ops._current_spec()
    actions = spec.extra['actions'] if spec else ()
    for i, key in enumerate(('a', 'n', 'w')):
        button = scenario_buttons[key]
        button.enabled = i < len(actions)
        if button.enabled:
            button.text = f"{actions[i]} [{key.upper()}]"
    simulation_test = _sector_simulation_test()
    simulation_button = scenario_buttons['f10']
    simulation_button.enabled = bool(simulation_test)
    simulation_button.text = f"{simulation_test[0]} [F10]" if simulation_test else ""
    options = ops.formation_options()
    selected = ops.selected_formation()
    for i, button in enumerate(formation_buttons):
        button.enabled = i < len(options)
        if button.enabled:
            choice = options[i]
            button.text = f"{choice.name} [{FORMATION_KEYS[i]}]"
            button.color = color.rgba(0.14, 0.32, 0.40, 1) if choice == selected else control_color


_refresh_context_buttons()
_render_scenario()
app.run()

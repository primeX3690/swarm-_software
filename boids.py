"""
boids.py — Mode A (Collective Brain) + formation geometry + 100-drone separation layer
======================================================================================
PRIMARY module for: flocking (Reynolds), formation slots (get_formation_offsets / rotate_offset /
move_toward_formation), staggered launch plan and corner-turn staggering.  (formation_fallback.py is only the
secondary safety net main.py falls back to if this module's formation API ever fails to import.)

v4.2 separation fix (100 drones, target >= 1.2 m, zero < 1.0 m near-miss):
  1. near-field repulsion  : inside SEPARATION_NEAR_RADIUS a steep (1/d^2-style) gain SEPARATION_NEAR_GAIN is added on top of the
                             old far-field separation (which was ~1/d and far too weak at 100-drone density);
  2. closing-speed clamp   : ORCA-style safety layer — closing speed toward any neighbour is limited to
                             (gap - MIN_SEPARATION_TARGET)/SEPARATION_HORIZON_S, reciprocal (each drone yields half), so two drones
                             flying head-on cannot reach each other inside one control interval;
  3. staggered launch      : launch_slot(i, n) -> pad grid (LAUNCH_PAD_SPACING), altitude layer, wave/slot delay, radial exit heading;
  4. corner stagger        : steer_to_waypoint() turns at sharp corners with a per-slot delay + turn-rate limit, so a column of
                             100 drones does not fold onto the same point at the same instant.
Honest limit: this is sensing-noise-aware but still a *local* rule; it is validated in benchmark.py (swarm100) with sensor noise on,
not proven for every possible scenario (e.g. wind gusts > the physics model, or non-boids planners in Mode B — those still pass through
the same clamp only if they call enforce_min_separation()).
"""
import math
import random

from ursina import Vec3

from config import (
    SEPARATION_RADIUS,
    ALIGNMENT_RADIUS,
    COHESION_RADIUS,
    SEPARATION_WEIGHT,
    ALIGNMENT_WEIGHT,
    COHESION_WEIGHT,
    STEER_SMOOTHING,
    DRONE_SPEED,
    STIGMERGY_VISIT_THRESHOLD,
    FORMATION_SPEED,
    FLIGHT_HEIGHT_MIN,
    FLIGHT_HEIGHT_MAX,
    MAX_SPEED_FACTOR,
    SEPARATION_NEAR_RADIUS,
    SEPARATION_NEAR_GAIN,
    MIN_SEPARATION_TARGET,
    SEPARATION_HORIZON_S,
    LAUNCH_PAD_SPACING,
    LAUNCH_SLOT_DT,
    LAUNCH_WAVE_SIZE,
    LAUNCH_WAVE_DT,
    LAYER_COUNT,
    LAYER_SPACING_M,
    CORNER_STAGGER_GROUPS,
    CORNER_STAGGER_DT,
    CORNER_TURN_RATE,
    LAYER_CLEAR_M,
    GROUND_SIZE,
    BOUNDARY_MARGIN_M,
    BOUNDARY_GAIN,
)
from navigation import relative_vector, nav_pos

ARENA_SIZE = GROUND_SIZE    # m; set_arena(n or size) when the swarm size differs from config.SWARM_SIZE (benchmark / main)
HARD_SEPARATION = True      # False = legacy behaviour (benchmark 'before' numbers only)
_NEIGHBOUR_CUTOFF = max(ALIGNMENT_RADIUS, COHESION_RADIUS, SEPARATION_RADIUS, SEPARATION_NEAR_RADIUS) + 1.0


# ---------------------------------------------------------------------------
# Staggered launch plan
# ---------------------------------------------------------------------------
_LAUNCH_CACHE = {}


def set_arena(size_or_n, by_count=False):
    """Arena edge length (m) used by the soft wall. by_count=True -> derive from swarm size via config.arena_size()."""
    global ARENA_SIZE
    from config import arena_size
    ARENA_SIZE = float(arena_size(size_or_n) if by_count else size_or_n)
    return ARENA_SIZE


def launch_slot(i, n, exit_heading=None):
    """Slot i of n -> dict(pad=(x, z), height, delay, heading=(hx, hz)).
    Pads are a centred grid (LAUNCH_PAD_SPACING); altitude layer = 2x2 checkerboard colour (neighbouring pads never share a layer).
    exit_heading=None  : radial exit (free-flock / Mode A demo): launch order = slot order, heading away from the grid centre.
    exit_heading=(hx,hz): mission launch: every drone leaves on the SAME heading and the pads nearest that heading launch FIRST
                          (rank by projection), so a drone is never overtaken by one launched behind it and flows never cross.
    delay = wave*LAUNCH_WAVE_DT + slot-in-wave*LAUNCH_SLOT_DT (rank-based)."""
    n = max(1, int(n))
    key = (n, None if exit_heading is None else (round(exit_heading[0], 4), round(exit_heading[1], 4)))
    plan = _LAUNCH_CACHE.get(key)
    if plan is None:
        cols = max(1, math.ceil(math.sqrt(n)))
        rows = math.ceil(n / cols)
        pads = [((k % cols - (cols - 1) / 2.0) * LAUNCH_PAD_SPACING, (k // cols - (rows - 1) / 2.0) * LAUNCH_PAD_SPACING) for k in range(n)]
        if exit_heading is None:
            rank = list(range(n))
        else:
            hl = math.hypot(*exit_heading) or 1.0
            hx0, hz0 = exit_heading[0] / hl, exit_heading[1] / hl
            order = sorted(range(n), key=lambda k: -(pads[k][0] * hx0 + pads[k][1] * hz0))
            rank = [0] * n
            for r, k in enumerate(order):
                rank[k] = r
        layers = [((k % cols) % 2) + 2 * ((k // cols) % 2) for k in range(n)]      # 2x2 checkerboard colouring
        plan = (pads, rank, layers)
        if len(_LAUNCH_CACHE) > 16:
            _LAUNCH_CACHE.clear()
        _LAUNCH_CACHE[key] = plan
    pads, rank, layers = plan
    x, z = pads[i % n]
    r = rank[i % n]
    h = min(FLIGHT_HEIGHT_MAX, FLIGHT_HEIGHT_MIN + layers[i % n] * LAYER_SPACING_M)
    delay = (r // LAUNCH_WAVE_SIZE) * LAUNCH_WAVE_DT + (r % LAUNCH_WAVE_SIZE) * LAUNCH_SLOT_DT
    if exit_heading is not None:
        hl = math.hypot(*exit_heading) or 1.0
        hx, hz = exit_heading[0] / hl, exit_heading[1] / hl
    else:
        d = math.hypot(x, z)
        hx, hz = (x / d, z / d) if d > 1e-6 else (math.cos(i * 2.399), math.sin(i * 2.399))
    return {'pad': (x, z), 'height': h, 'delay': delay, 'heading': (hx, hz)}


def corner_turn_delay(slot, n=None):
    """Per-slot delay (s) before a drone begins a sharp corner turn (staggered so the swarm unfolds as a wave)."""
    return (int(slot) % max(1, CORNER_STAGGER_GROUPS)) * CORNER_STAGGER_DT


# ---------------------------------------------------------------------------
# Safety layer: closing-speed clamp (works on any planner's output velocity)
# ---------------------------------------------------------------------------
def enforce_min_separation(drone, neighbours):
    """neighbours: [(rel_vector_to_neighbour, neighbour_velocity)].  Limits horizontal closing speed so
    the 3-D distance stays >= MIN_SEPARATION_TARGET with margin; reciprocal (each side yields half)."""
    v = drone.velocity
    prepared = []
    for rel, ov in neighbours:
        dy = abs(rel.y)
        need = math.sqrt(max(MIN_SEPARATION_TARGET * MIN_SEPARATION_TARGET - dy * dy, 0.0))
        if need <= 0.0:
            continue
        hd = math.hypot(rel.x, rel.z)
        if hd < 1e-6:
            a = (getattr(drone, 'id', 0) or 0) * 2.399
            ux, uz = math.cos(a), math.sin(a)
        else:
            ux, uz = rel.x / hd, rel.z / hd
        prepared.append((ux, uz, ov.x, ov.z, (hd - need) / SEPARATION_HORIZON_S))
    for _ in range(3):                      # Gauss-Seidel passes: one neighbour's fix must not undo another's
        changed = False
        for ux, uz, ovx, ovz, allowed in prepared:
            closing = (v.x - ovx) * ux + (v.z - ovz) * uz        # > 0 : approaching
            if closing > allowed:
                k = 0.5 * (closing - allowed) if _ == 0 else (closing - allowed)
                v.x -= ux * k
                v.z -= uz * k
                changed = True
        if not changed:
            break
    vmax = DRONE_SPEED * MAX_SPEED_FACTOR
    hs = math.hypot(v.x, v.z)
    if hs > vmax:
        v.x *= vmax / hs
        v.z *= vmax / hs


def _wall_steer(drone):
    """Soft arena wall: steer inward inside BOUNDARY_MARGIN_M (uses the drone's belief position). Avoids the
    hard-bounce velocity flip at the border where a whole column of drones used to fold onto each other."""
    p = nav_pos(drone)
    half = ARENA_SIZE / 2.0
    sx = sz = 0.0
    m = BOUNDARY_MARGIN_M
    if p.x > half - m: sx = -(p.x - (half - m)) / m
    elif p.x < -half + m: sx = ((-half + m) - p.x) / m
    if p.z > half - m: sz = -(p.z - (half - m)) / m
    elif p.z < -half + m: sz = ((-half + m) - p.z) / m
    return Vec3(sx, 0, sz) * (BOUNDARY_GAIN * DRONE_SPEED * 0.25)


def _wall_damp(drone):
    """Remove the outward velocity component as the drone nears the arena edge (it must never reach the hard border,
    where drone.py flips velocity and neighbours pile up)."""
    p = nav_pos(drone)
    half = ARENA_SIZE / 2.0
    m = BOUNDARY_MARGIN_M
    v = drone.velocity
    for axis in ('x', 'z'):
        pos, vel = getattr(p, axis), getattr(v, axis)
        d_wall = half - abs(pos)
        if d_wall < m and pos * vel > 0:                       # moving outward
            k = max(0.0, (d_wall - 0.5) / (m - 0.5))
            setattr(v, axis, vel * k)


def apply_boids_rules(drone, all_drones):
    """
    Mode A: Collective Brain.
    Har drone apne aas-paas ke drones dekh kar 3 rules follow karta hai:
      1. Separation — bahut paas ke drone se door bhaago (collision avoid)   [v4.2: near-field gain + closing clamp]
      2. Alignment  — nearby drones ki average direction follow karo
      3. Cohesion   — nearby group ke center ki taraf khichav mehsoos karo
    Result: emergent flocking — koi central controller nahi, phir bhi group
    ek saath organized tareeke se move karta hai.
    """
    separation = Vec3(0, 0, 0)
    near = Vec3(0, 0, 0)
    alignment = Vec3(0, 0, 0)
    cohesion = Vec3(0, 0, 0)

    sep_count = 0
    align_count = 0
    coh_count = 0
    close = []

    px, pz = drone.position.x, drone.position.z
    for other in all_drones:
        if other.id == drone.id or other.compromised:
            continue
        # BUGFIX: grounded/takeoff/landing/landed drones bhi flock ko khichte the (cohesion/
        # alignment mein count hote the) — ab sirf udte hue drones flock ka hissa hain.
        ostate = getattr(other, 'state', 'flying')
        # takeoff / landing / rth drones are *obstacles* (separation + clamp only; no alignment/cohesion pull).
        avoid_only = ostate in ('takeoff', 'landing', 'rth')
        if ostate != 'flying' and not avoid_only:
            continue
        # cheap culling before the (noisy) relative measurement: 100-drone runs are O(n^2)
        if abs(other.position.x - px) > _NEIGHBOUR_CUTOFF or abs(other.position.z - pz) > _NEIGHBOUR_CUTOFF:
            continue

        # Neighbour ko drone apne vision/radar/UWB se *relative* measure karta hai (noisy) —
        # GNSS/absolute position pe depend nahi, isliye GNSS-denied mein bhi flocking chalti hai.
        rel = relative_vector(drone, other)      # other - drone (measured)
        dist = rel.length()

        if avoid_only and not HARD_SEPARATION:
            continue
        if dist < SEPARATION_RADIUS and dist > 0 and not (HARD_SEPARATION and abs(rel.y) >= LAYER_CLEAR_M):
            push_away = (-rel).normalized()
            separation += push_away / dist
            sep_count += 1

        vertically_clear = HARD_SEPARATION and abs(rel.y) >= LAYER_CLEAR_M      # other altitude layer: 3-D gap already >= MIN_SEPARATION_M
        if HARD_SEPARATION and dist < SEPARATION_NEAR_RADIUS and not vertically_clear:
            d = max(dist, 0.15)
            if dist > 1e-6:
                near += (-rel).normalized() * (SEPARATION_NEAR_RADIUS / d - 1.0) ** 2
            else:
                a = (getattr(drone, 'id', 0) or 0) * 2.399
                near += Vec3(math.cos(a), 0, math.sin(a)) * 25.0
            close.append((rel, Vec3(0, 0, 0) if avoid_only else other.velocity))

        if avoid_only:
            continue

        if dist < ALIGNMENT_RADIUS:
            alignment += other.velocity
            align_count += 1

        if dist < COHESION_RADIUS:
            cohesion += rel                      # relative offsets ka average = centroid direction
            coh_count += 1

    steer = Vec3(0, 0, 0)

    if sep_count > 0:
        separation /= sep_count
        steer += separation * SEPARATION_WEIGHT

    if HARD_SEPARATION and close:
        steer += near * SEPARATION_NEAR_GAIN      # sum (not mean): many close neighbours push harder

    if HARD_SEPARATION:
        steer += _wall_steer(drone)

    if align_count > 0:
        alignment /= align_count
        if alignment.length() > 0:
            alignment = alignment.normalized() * DRONE_SPEED
        steer += (alignment - drone.velocity) * ALIGNMENT_WEIGHT

    if coh_count > 0:
        desired = cohesion / coh_count           # already relative to this drone
        if desired.length() > 0:
            desired = desired.normalized() * DRONE_SPEED
        # crowd-adaptive cohesion: in a dense flock (100 drones) full cohesion collapses the swarm to ~1.5 m spacing
        crowd = 1.0 / (1.0 + 0.35 * max(0, coh_count - 4)) if HARD_SEPARATION else 1.0
        steer += (desired - drone.velocity) * COHESION_WEIGHT * crowd

    drone.velocity += steer * STEER_SMOOTHING
    drone.velocity.y = 0  # roughly level flight

    if drone.velocity.length() > 0:
        drone.velocity = drone.velocity.normalized() * DRONE_SPEED

    if HARD_SEPARATION:
        _wall_damp(drone)
        if close:
            enforce_min_separation(drone, close)
            _wall_damp(drone)


def safety_pass(drone, all_drones):
    """FINAL separation guard for Mode A: call after every other velocity modifier (stigmergy, obstacle/threat avoid ...) and just
    before drone.move(). Recomputes the close same-layer neighbours and re-applies the closing-speed clamp + soft-wall damp."""
    if not HARD_SEPARATION:
        return
    close = []
    px, pz = drone.position.x, drone.position.z
    for other in all_drones:
        if other.id == drone.id or other.compromised:
            continue
        ostate = getattr(other, 'state', 'flying')
        if ostate not in ('flying', 'takeoff', 'landing', 'rth'):
            continue
        if abs(other.position.x - px) > SEPARATION_NEAR_RADIUS + 1.0 or abs(other.position.z - pz) > SEPARATION_NEAR_RADIUS + 1.0:
            continue
        rel = relative_vector(drone, other)
        if abs(rel.y) >= LAYER_CLEAR_M or rel.length() >= SEPARATION_NEAR_RADIUS:
            continue
        close.append((rel, other.velocity if ostate in ('flying', 'rth') else Vec3(0, 0, 0)))
    if close:
        enforce_min_separation(drone, close)
    _wall_damp(drone)


# ---------------------------------------------------------------------------
# Waypoint following with staggered sharp-corner turns
# ---------------------------------------------------------------------------
def steer_to_waypoint(drone, wp_xz, dt, slot=0, state=None, arrive_r=3.0, weight=1.0):
    """Blend a goal heading into drone.velocity (call BEFORE apply_boids_rules so separation still wins).
    `state` is a per-drone dict (keeps the corner timer). On arrival at a waypoint the drone holds its heading for
    corner_turn_delay(slot) seconds (slowing a little), then turns at <= CORNER_TURN_RATE rad/s. Returns True when the waypoint advanced."""
    st = state if state is not None else drone.__dict__.setdefault('_wp_state', {})
    est = nav_pos(drone)
    dx, dz = wp_xz[0] - est.x, wp_xz[1] - est.z
    dist = math.hypot(dx, dz)
    advanced = False
    if dist < arrive_r and st.get('hold') is None:
        st['hold'] = corner_turn_delay(slot)
    if st.get('hold') is not None:
        st['hold'] -= dt
        if st['hold'] <= 0:
            st['hold'] = None
            advanced = True
        return advanced                                   # keep flying on the old heading while holding
    if dist < 1e-6:
        return False
    desired = math.atan2(dz, dx)
    cur = math.atan2(drone.velocity.z, drone.velocity.x) if (drone.velocity.x or drone.velocity.z) else desired
    err = (desired - cur + math.pi) % (2 * math.pi) - math.pi
    step = max(-CORNER_TURN_RATE * dt, min(CORNER_TURN_RATE * dt, err)) * weight
    cur += step
    drone.velocity = Vec3(math.cos(cur) * DRONE_SPEED, 0, math.sin(cur) * DRONE_SPEED)
    return advanced


# ---------------------------------------------------------------------------
# Formation geometry + controller (primary — formation_fallback.py is only the secondary copy)
# ---------------------------------------------------------------------------
FORMATION_SPACING = 2.5


def get_formation_offsets(shape, n):
    """shape: grid | circle | v | expanding_square -> [Vec3 offset ...] (spacing >= 2.5 m, > MIN_SEPARATION_M)."""
    n = max(0, int(n))
    S = FORMATION_SPACING
    if shape == 'circle':
        r = max(S, S * n / (2 * math.pi))
        return [Vec3(r * math.cos(2 * math.pi * i / n), 0, r * math.sin(2 * math.pi * i / n)) for i in range(n)]
    if shape == 'v':
        out = [Vec3(0, 0, 0)]
        for i in range(1, n):
            k, side = (i + 1) // 2, (1 if i % 2 else -1)
            out.append(Vec3(side * k * S * 0.8, 0, -k * S))
        return out[:n]
    if shape == 'expanding_square':
        out, x, z, step, d = [Vec3(0, 0, 0)], 0, 0, 1, 0
        dirs = [(1, 0), (0, 1), (-1, 0), (0, -1)]
        while len(out) < n:
            for _ in range(2):
                for _ in range(step):
                    x += dirs[d % 4][0]; z += dirs[d % 4][1]
                    out.append(Vec3(x * S, 0, z * S))
                d += 1
            step += 1
        return out[:n]
    cols = max(1, math.ceil(math.sqrt(n)))                     # grid (default)
    rows = math.ceil(n / cols)
    return [Vec3((i % cols - (cols - 1) / 2) * S, 0, (i // cols - (rows - 1) / 2) * S) for i in range(n)]


def rotate_offset(offset, heading):
    c, s = math.cos(heading), math.sin(heading)
    return offset.x * c - offset.z * s, offset.x * s + offset.z * c


def move_toward_formation(drone, target, dt, wind_force=None):
    """Drone -> slot (no overshoot). Caller passes nav_target(d, slot) so the controller runs on the drone's BELIEF."""
    to = Vec3(target.x - drone.position.x, 0, target.z - drone.position.z)
    dist = to.length()
    if dist > 1e-6:
        speed = min(FORMATION_SPEED, dist / max(dt, 1e-3) * 0.9)
        v = to.normalized() * speed
        drone.velocity = Vec3(v.x, drone.velocity.y, v.z)
    else:
        drone.velocity = Vec3(0, drone.velocity.y, 0)
    if hasattr(drone, 'look_at') and drone.velocity.length() > 0.01:
        drone.look_at(drone.position + drone.velocity)
    try:
        drone.move(dt, wind_force)
    except TypeError:
        drone.move(dt)


def apply_stigmergy_avoidance(drone, heatmap_visits, cell_size, grid_resolution):
    """
    Real swarm intelligence: drone un cells se halka door bhaagta hai jo
    zyada visit ho chuke hain — isse swarm apne aap naye area explore
    karta hai bina kisi ko explicitly bataye 'wahan jao'. Yehi stigmergy
    hai — indirect coordination environment ke through, jaisa chींटियाँ
    pheromone trail se karti hain.
    """
    # BUGFIX: int() negative coords ko galat round karta tha — floor() use karo
    pos = nav_pos(drone)                     # drone apne belief se cell dekhta hai
    col = math.floor((pos.x / cell_size) + grid_resolution / 2)
    row = math.floor((pos.z / cell_size) + grid_resolution / 2)

    visits = heatmap_visits.get((row, col), 0)
    if visits > STIGMERGY_VISIT_THRESHOLD:
        angle = random.uniform(0, 2 * math.pi)
        nudge = Vec3(math.cos(angle), 0, math.sin(angle)) * 0.3
        drone.velocity += nudge   






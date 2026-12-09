"""
navigation.py — SwarmOS GNSS-denied localization
=================================================
BUGFIX (design gap): pehle GNSS-denied sirf dikhawa tha — `estimated_position` drift
hoti thi par saari navigation (RTH, obstacle, threat, formation, RL) TRUE position se
hoti thi, to drift ka koi asar hi nahi tha.

Ab har drone ek `Navigator` rakhta hai jo sirf *sensors* se belief banata hai:

  predict   : VIO/INS velocity (true velocity + slowly-varying bias + white noise) ko
              integrate karta hai  -> dead-reckoning drift jo time ke saath badhta hai
  GNSS fix  : jab GNSS available ho (apply_sensor_noise ke saath noisy fix)  -> Kalman update;
              filter velocity-bias ko bhi state mein rakhta hai, to GNSS ke saath udte hue
              bias calibrate ho jaata hai aur denial ke baad drift kam hota hai
  Landmark  : surveyed ground beacon range mein ho to absolute fix
  Ranging   : comms-linked peers se UWB range -> cooperative localization. Sirf wahi peer
              reference banta hai jiski position uncertainty apni se kam ho (anchor-to-follower
              information flow; circular double-counting nahi).

Filter 4-state Kalman (position + velocity-bias; pure Python, numpy ke bina), isliye `sigma()` ek honest
uncertainty hai jise HUD / tests true error ke saath compare karte hain.

Baaki modules sirf teen helper use karte hain:
  nav_pos(drone)            — drone ka belief (estimated_position; na ho to true position)
  nav_target(drone, target) — absolute target ko 'belief-frame' command mein badalta hai
  relative_vector(a, b)     — neighbour ka noisy relative vector (vision/radar; GNSS-independent)
"""
import math
import random
from ursina import Vec3

from config import (
    GNSS_NOISE_SIGMA, GNSS_RATE_HZ,
    INS_VELOCITY_NOISE, INS_BIAS_INIT_SIGMA, INS_BIAS_RANDOM_WALK, INS_BIAS_CALIB_TAU,
    RANGING_NOISE_SIGMA, NAV_RANGE_RATE_HZ, NAV_MAX_RANGE_PEERS,
    LANDMARKS, LANDMARK_RANGE, LANDMARK_NOISE_SIGMA, LANDMARK_RATE_HZ,
    RELATIVE_SENSING_NOISE,
)
from physics import apply_sensor_noise

AIRBORNE_STATES = ('takeoff', 'flying', 'rth', 'landing')
NAV_ANCHOR_FRESH = 1.0       # s: itne time ke andar absolute fix wala peer 'anchor' (independent error)
NAV_RELAY_INFLATE = 4.0      # relayed peer (khud kisi aur se corrected) ki uncertainty ko inflate


# ---------------------------------------------------------------------------
# Tiny helpers used by other modules (duck-typed: MockDrone/PX4Drone bhi chalte hain)
# ---------------------------------------------------------------------------
def nav_pos(drone):
    """Drone ka apna belief. Navigator na ho (MockDrone/benchmark) to true position."""
    est = getattr(drone, 'estimated_position', None)
    return est if est is not None else drone.position


def nav_target(drone, target):
    """Absolute `target` (world frame) ko us command mein badlo jo drone *apne belief* se
    dega: true_position + (target - belief). Isse formation.py jaise true-position-wala
    controller bhi bina edit ke estimate se chalta hai (control law sirf target-position ka
    difference use karta hai)."""
    return drone.position + (target - nav_pos(drone))


def relative_vector(a, b):
    """Drone `a` ke frame mein neighbour `b` ka noisy relative vector (vision/radar/UWB —
    GNSS pe depend nahi karta). Boids/collision-avoidance isi se chalta hai."""
    return apply_sensor_noise(b.position - a.position, sigma=RELATIVE_SENSING_NOISE, vertical=True)


def gnss_available(drone, spectrum=None):
    """GNSS tab nahi milta jab (a) user/global denial flag ya (b) jammer GNSS-jam range mein."""
    if getattr(drone, 'gnss_denied', False) or getattr(drone, 'hybrid_gnss_denied', False):
        return False
    if spectrum is not None and spectrum.gnss_jammed_at(drone.position):
        return False
    return True


# ---------------------------------------------------------------------------
# Navigator — 4-state Kalman filter: [x, z, bias_x, bias_z]
# ---------------------------------------------------------------------------
def _mm(A, B):
    Bt = list(zip(*B))
    return [[sum(a * b for a, b in zip(row, col)) for col in Bt] for row in A]


def _mt(A):
    return [list(r) for r in zip(*A)]


def _inv(S):
    n = len(S)
    if n == 1:
        return [[1.0 / S[0][0]]]
    det = S[0][0] * S[1][1] - S[0][1] * S[1][0]
    return [[S[1][1] / det, -S[0][1] / det], [-S[1][0] / det, S[0][0] / det]]


class Navigator:
    """
    State s = [x, z, bx, bz]  (x,z = position belief, b = VIO/INS velocity-bias estimate).
    Model:   x' = x + (v_measured - b) dt     (v_measured = v_true + b_true + noise)
    Error:   dx' = dx - db*dt + noise ,  db' = random walk
    GNSS / landmark = position measurement, ranging = scalar range measurement. Bias GNSS ke
    saath udte hue (aur anchor/landmark fixes se) khud observable hota hai — isliye
    denial ke baad drift pehle se kam hota hai.
    """
    def __init__(self, x, z):
        self.s = [float(x), float(z), 0.0, 0.0]
        pg, pb = GNSS_NOISE_SIGMA ** 2, INS_BIAS_INIT_SIGMA ** 2
        self.P = [[pg, 0, 0, 0], [0, pg, 0, 0], [0, 0, pb, 0], [0, 0, 0, pb]]
        self.bias_true = [random.gauss(0, INS_BIAS_INIT_SIGMA), random.gauss(0, INS_BIAS_INIT_SIGMA)]
        self.prev_true = None
        self._t_gnss = self._t_range = self._t_lm = 0.0
        self.mode = 'GNSS'          # 'GNSS' | 'DEAD-RECKONING'
        self.rejected_ranges = 0
        self.anchor_age = 1e9       # s since last independent absolute fix (GNSS/landmark)
        # --- v3 additions (nav_modes.py): sensor grade + GNSS trust guard (None => old behaviour) ---
        self.ins_dx = 0.0
        self.ins_dz = 0.0
        self.t_total = 0.0          # filter time (s), used by nav_modes guard
        self.ins_scale = 1.0        # 1.0 = VIO-grade (config); <1 tactical IMU/DVL, >1 raw consumer MEMS
        self.guard = None           # nav_modes.GNSSGuard (spoof/consistency check) or None

    def set_grade(self, scale):
        """Inertial/VIO sensor grade multiplier (noise, bias, random walk). Filter ko bhi pata hota hai
        (Q/P scale hote hain) taaki sigma() honest rahe."""
        ratio = scale / self.ins_scale
        self.ins_scale = scale
        self.bias_true = [b * ratio for b in self.bias_true]
        self.P[2][2] *= ratio ** 2
        self.P[3][3] *= ratio ** 2

    @property
    def x(self):
        return self.s[0]

    @property
    def z(self):
        return self.s[1]

    # -- uncertainty -----------------------------------------------------
    def pos_cov(self):
        return self.P[0][0], self.P[0][1], self.P[1][1]

    def trace(self):
        return self.P[0][0] + self.P[1][1]

    def sigma(self):
        """1-sigma radial position uncertainty (m)."""
        return math.sqrt(max(0.0, self.trace() / 2.0))

    def mahalanobis2(self, true_x, true_z):
        """e^T P^-1 e — consistency check (2 dof: 99.7% < 11.8 agar filter honest hai)."""
        ex, ez = self.s[0] - true_x, self.s[1] - true_z
        pxx, pxz, pzz = self.pos_cov()
        det = pxx * pzz - pxz ** 2
        if det <= 1e-12:
            return float('inf')
        return (pzz * ex * ex - 2 * pxz * ex * ez + pxx * ez * ez) / det

    # -- predict ---------------------------------------------------------
    def predict(self, vx, vz, dt):
        """SIMULATION: (vx, vz) = TRUE velocity; sensor model (bias + noise) yahin inject hota hai,
        phir filter ko sirf measured velocity milti hai (predict_measured)."""
        rw = INS_BIAS_RANDOM_WALK * self.ins_scale * math.sqrt(dt)
        self.bias_true[0] += random.gauss(0, rw)
        self.bias_true[1] += random.gauss(0, rw)

        n = INS_VELOCITY_NOISE * self.ins_scale / math.sqrt(dt)      # density -> per-sample (frame-rate independent)
        self.predict_measured(vx + self.bias_true[0] + random.gauss(0, n),
                              vz + self.bias_true[1] + random.gauss(0, n), dt)

    def predict_measured(self, vm_x, vm_z, dt):
        """REAL HARDWARE (PX4 / VIO / optical-flow): sensor se aayi *measured* velocity (m/s, world
        frame) seedhe filter ko do — koi simulated noise inject nahi hota."""
        s = self.s
        s[0] += (vm_x - s[2]) * dt
        s[1] += (vm_z - s[3]) * dt
        self.t_total += dt
        self.ins_dx += (vm_x - s[2]) * dt      # accumulated inertial/VIO displacement (nav_modes GNSS guard)
        self.ins_dz += (vm_z - s[3]) * dt

        F = [[1, 0, -dt, 0], [0, 1, 0, -dt], [0, 0, 1, 0], [0, 0, 0, 1]]
        P = _mm(_mm(F, self.P), _mt(F))
        qp = (INS_VELOCITY_NOISE * self.ins_scale) ** 2 * dt
        qb = (INS_BIAS_RANDOM_WALK * self.ins_scale) ** 2 * dt
        P[0][0] += qp
        P[1][1] += qp
        P[2][2] += qb
        P[3][3] += qb
        self.P = P

    # -- generic KF measurement update (Joseph form) ------------------------
    def _update(self, H, y, R, gate=None):
        P = self.P
        Ht = _mt(H)
        PHt = _mm(P, Ht)
        S = _mm(H, PHt)
        for i in range(len(R)):
            for j in range(len(R)):
                S[i][j] += R[i][j]
        Sinv = _inv(S)
        if gate is not None:
            m2 = sum(y[i] * Sinv[i][j] * y[j] for i in range(len(y)) for j in range(len(y)))
            if m2 > gate:
                return False
        K = _mm(PHt, Sinv)
        for i in range(4):
            self.s[i] += sum(K[i][j] * y[j] for j in range(len(y)))
        KH = _mm(K, H)
        IKH = [[(1.0 if i == j else 0.0) - KH[i][j] for j in range(4)] for i in range(4)]
        Pn = _mm(_mm(IKH, P), _mt(IKH))
        KRKt = _mm(_mm(K, R), _mt(K))
        for i in range(4):
            for j in range(4):
                Pn[i][j] += KRKt[i][j]
        for i in range(4):                          # symmetrize
            for j in range(i + 1, 4):
                avg = 0.5 * (Pn[i][j] + Pn[j][i])
                Pn[i][j] = Pn[j][i] = avg
        self.P = Pn
        return True

    # -- absolute fix (GNSS / landmark) -------------------------------------
    def position_fix(self, zx, zz, r_sigma):
        H = [[1, 0, 0, 0], [0, 1, 0, 0]]
        R = [[r_sigma ** 2, 0], [0, r_sigma ** 2]]
        self._update(H, [zx - self.s[0], zz - self.s[1]], R)

    # -- cooperative range update ---------------------------------------------
    def range_update(self, peer_x, peer_z, peer_pxx, peer_pxz, peer_pzz, r_meas, r_sigma, peer_inflate=1.0):
        dx, dz = self.s[0] - peer_x, self.s[1] - peer_z
        r_hat = math.hypot(dx, dz)
        if r_hat < 0.2:
            return False
        ux, uz = dx / r_hat, dz / r_hat
        peer_u = ux * (peer_pxx * ux + peer_pxz * uz) + uz * (peer_pxz * ux + peer_pzz * uz)
        # peer uncertainty ko measurement noise ki tarah treat; relayed (non-anchor) peer ka error
        # hamare error se correlated ho sakta hai => covariance-intersection jaisa inflate
        R = [[r_sigma ** 2 + peer_u * peer_inflate]]
        ok = self._update([[ux, uz, 0, 0]], [r_meas - r_hat], R, gate=16.0)   # 4-sigma innovation gate
        if not ok:
            self.rejected_ranges += 1
        return ok


def ensure_nav(drone):
    nav = getattr(drone, 'nav', None)
    if nav is None:
        nav = Navigator(drone.position.x, drone.position.z)
        drone.nav = nav
    return nav


def cooperative_ranging(drones, navs, links, dt, range_fn):
    """
    Comms-linked peers ke beech range updates. `range_fn(i, j)` -> measured range (m).
    Simulation mein truth+noise; real hardware (px4_nav_bridge) mein UWB driver ka measurement.
    Sirf airborne drones; peer tabhi reference banta hai jab uski uncertainty apni se kam ho.
    """
    neighbours = {}
    for i, j in links:
        neighbours.setdefault(i, []).append(j)
        neighbours.setdefault(j, []).append(i)

    snap = [(n.x, n.z) + n.pos_cov() for n in navs]      # snapshot: update-order ka bias nahi
    for i, (d, nav) in enumerate(zip(drones, navs)):
        if d.state not in AIRBORNE_STATES or i not in neighbours:
            continue
        nav._t_range += dt
        if nav._t_range < 1.0 / NAV_RANGE_RATE_HZ:
            continue
        nav._t_range = 0.0

        my_trace = nav.trace()
        cands = [j for j in neighbours[i]
                 if drones[j].state in AIRBORNE_STATES and (snap[j][2] + snap[j][4]) < 0.8 * my_trace]
        cands.sort(key=lambda j: snap[j][2] + snap[j][4])
        for j in cands[:NAV_MAX_RANGE_PEERS]:
            px, pz, pxx, pxz, pzz = snap[j]
            inflate = 1.0 if navs[j].anchor_age < NAV_ANCHOR_FRESH else NAV_RELAY_INFLATE
            nav.range_update(px, pz, pxx, pxz, pzz, range_fn(i, j), RANGING_NOISE_SIGMA, peer_inflate=inflate)


# ---------------------------------------------------------------------------
# Swarm-level update (har frame ek baar, drones ke move() ke BAAD)
# ---------------------------------------------------------------------------
def update_swarm_navigation(drones, dt, links=(), spectrum=None):
    """
    drones   : list (Drone / MockDrone / PX4Drone)
    links    : comms-up drone-index pairs [(i, j), ...] — cooperative ranging sirf inhi pe
               (jammed link pe ranging/estimate-sharing nahi ho sakta)
    spectrum : spectrum.SpectrumEnvironment (GNSS-jam zone ke liye); None => sirf gnss_denied flag
    Returns stats dict: mean/max horizontal error, counts.
    """
    if dt <= 1e-6:
        return {'mean_err': 0.0, 'max_err': 0.0, 'gnss': 0, 'denied': 0, 'jammed': 0}

    navs = [ensure_nav(d) for d in drones]

    # 1) predict + absolute sensors
    for d, nav in zip(drones, navs):
        pos = d.position
        if nav.prev_true is None:
            nav.prev_true = Vec3(pos.x, pos.y, pos.z)
        vx = (pos.x - nav.prev_true.x) / dt
        vz = (pos.z - nav.prev_true.z) / dt
        nav.prev_true = Vec3(pos.x, pos.y, pos.z)

        gnss_ok = gnss_available(d, spectrum)
        d.gnss_jammed = bool(spectrum is not None and spectrum.gnss_jammed_at(pos))
        nav.mode = 'GNSS' if gnss_ok else 'DEAD-RECKONING'

        nav.anchor_age += dt
        if d.state in AIRBORNE_STATES:               # grounded/landed: ZUPT — drift nahi
            nav.predict(vx, vz, dt)

        if gnss_ok:
            nav._t_gnss += dt
            if nav._t_gnss >= 1.0 / GNSS_RATE_HZ:
                nav._t_gnss = 0.0
                fix_sigma = nav.guard.sigma_for(GNSS_NOISE_SIGMA, d) if nav.guard is not None else GNSS_NOISE_SIGMA
                fix = apply_sensor_noise(Vec3(pos.x, 0, pos.z), sigma=fix_sigma)     # RTK => cm-level fix
                spoof = getattr(d, 'gnss_spoof', None)          # attacker's offset on the GNSS fix (nav_modes)
                if spoof is not None:
                    fix = Vec3(fix.x + spoof.x, 0, fix.z + spoof.z)
                r_sig = GNSS_NOISE_SIGMA
                accept = True
                if nav.guard is not None:                       # GPS trust check + RTK sigma (nav_modes)
                    accept, r_sig = nav.guard.check(nav, fix.x, fix.z, GNSS_NOISE_SIGMA, d)
                if accept:
                    nav.position_fix(fix.x, fix.z, r_sig)
                    nav.anchor_age = 0.0

        if LANDMARKS and d.state in AIRBORNE_STATES:
            nav._t_lm += dt
            if nav._t_lm >= 1.0 / LANDMARK_RATE_HZ:
                nav._t_lm = 0.0
                for lm in LANDMARKS:
                    if math.hypot(pos.x - lm[0], pos.z - lm[2]) < LANDMARK_RANGE:
                        fix = apply_sensor_noise(Vec3(pos.x, 0, pos.z), sigma=LANDMARK_NOISE_SIGMA)
                        nav.position_fix(fix.x, fix.z, LANDMARK_NOISE_SIGMA)
                        nav.anchor_age = 0.0
                        break
        local_fixes = getattr(d, 'local_nav_fixes', None)
        if not gnss_ok and local_fixes is not None and d.state in AIRBORNE_STATES:
            local_fixes.update(d, nav, dt)

    # 2) cooperative ranging over live comms links
    def sim_range(i, j):
        true_r = math.hypot(drones[i].position.x - drones[j].position.x,
                            drones[i].position.z - drones[j].position.z)
        return true_r + random.gauss(0, RANGING_NOISE_SIGMA)

    cooperative_ranging(drones, navs, links, dt, sim_range)

    # 3) publish belief + stats
    errs = []
    n_gnss = n_jam = 0
    for d, nav in zip(drones, navs):
        d.estimated_position = Vec3(nav.x, d.position.y, nav.z)       # y = barometer (true)
        err = math.hypot(nav.x - d.position.x, nav.z - d.position.z)
        d.nav_error = err
        d.nav_sigma = nav.sigma()
        if d.state in AIRBORNE_STATES:
            errs.append(err)
        if nav.mode == 'GNSS':
            n_gnss += 1
        if getattr(d, 'gnss_jammed', False):
            n_jam += 1

    return {
        'mean_err': sum(errs) / len(errs) if errs else 0.0,
        'max_err': max(errs) if errs else 0.0,
        'gnss': n_gnss,
        'denied': len(drones) - n_gnss,
        'jammed': n_jam,
    }

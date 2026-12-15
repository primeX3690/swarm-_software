# ============================================
# CONFIG — SwarmOS global settings
# ============================================

# --- World ---
GROUND_SIZE = 40          # ground plane ki width/depth
FLIGHT_HEIGHT_MIN = 2     # drones is height ke neeche nahi jayenge
FLIGHT_HEIGHT_MAX = 6     # drones is height ke upar nahi jayenge

# --- Swarm ---
import os as _os
SWARM_SIZE = int(_os.environ.get('SWARMOS_SWARM_SIZE', 15))   # e.g. set SWARMOS_SWARM_SIZE=100 for the 100-drone run
ARENA_M_PER_SQRT_DRONE = 8.5      # v4.2: arena grows with swarm size so density stays constant (15 drones -> 40 m as before, 100 -> 85 m)


def arena_size(n):
    return max(40, int(-(-ARENA_M_PER_SQRT_DRONE * (max(1, n) ** 0.5) // 1)))


GROUND_SIZE = max(GROUND_SIZE, arena_size(SWARM_SIZE))
DRONE_SPEED = 4.0

# --- Mode A: Boids (Collective Brain) ---
SEPARATION_RADIUS = 2.0
ALIGNMENT_RADIUS = 5.0
COHESION_RADIUS = 6.0

SEPARATION_WEIGHT = 1.8
ALIGNMENT_WEIGHT = 1.0
COHESION_WEIGHT = 0.8

STEER_SMOOTHING = 0.05    # kitni jaldi velocity naye direction mein badle

# --- Mode B: Individual Brain ---
DECISION_INTERVAL_MIN = 60   # frames — naya random decision lene se pehle minimum wait
DECISION_INTERVAL_MAX = 150  # frames — maximum wait

# --- Colors ---
MODE_A_COLOR = (0.1, 0.8, 1.0, 1)   # cyan = collective
MODE_B_COLOR = (1.0, 0.5, 0.1, 1)   # orange = individual


# --- Obstacle ---
OBSTACLE_POSITION = (0, 3, 0)
OBSTACLE_RADIUS = 3.0
OBSTACLE_AVOID_WEIGHT = 5.0

# --- Threat ---
THREAT_POSITION = (10, 3, 10)
THREAT_RADIUS = 6.0
THREAT_FLEE_WEIGHT = 3.0
THREAT_SURROUND_RADIUS = 5.0


ENABLE_HEATMAP = False   # H key se toggle hoga   
TAKEOFF_SPEED = 0.5    # takeoff ke speed 
LANDING_SPEED = 0.5

FORMATION_SPEED = 9.0  # formation follow krte time speed - patrol se tej honi chahiye


COMMS_RADIUS = 8.0      # kitni door tak drones data share kar sakte hain
SYNC_INTERVAL = 20      # kitne frames baad sync check ho (performance ke liye)


# --- RF / Jammer (spectrum.py) -------------------------------------------
# Jammer ab coin-flip nahi hai: real link budget (path-loss + SINR), shared-key
# frequency hopping, aur 4 jammer types (spot / sweep / barrage / follower).
JAMMER_POSITION = (-12, 3, -12)
JAMMER_RADIUS = 7.0              # barrage-denial radius (sphere visual yehi dikhata hai)
FREQUENCIES = [1, 2, 3, 4, 5]    # channel ids
CHANNEL_MHZ = {1: 902.5, 2: 909.5, 3: 916.5, 4: 923.5, 5: 927.5}   # 915 MHz ISM band

JAMMER_MODE = 'barrage'          # 'spot' | 'sweep' | 'barrage' | 'follower'
JAMMER_MODES = ['barrage', 'spot', 'sweep', 'follower']   # 'U' key isi order mein cycle karta hai
JAMMER_SPOT_CHANNEL = 3
JAMMER_SWEEP_DWELL = 0.10        # s per channel
JAMMER_FOLLOWER_DELAY = 0.12     # s: follower ko hop detect karke retune karne mein itna time lagta hai

HOP_DWELL = 0.25                 # s per hop slot
HOP_KEY = b"swarmos-demo-hop-key"   # DEMO ONLY — real mission mein pre-mission provision hoti hai (secret)
AFH_ENABLED = True               # adaptive frequency hopping (jammed channel blacklist)
AFH_LAG = 0.5                    # s: blacklist swarm mein gossip hone ka delay
AFH_BLACKLIST_SECONDS = 6.0
AFH_MIN_CHANNELS = 2

RF_NOISE_FLOOR_DBM = -100.0
RF_PATHLOSS_EXP = 2.7
RF_SNR_MIN_DB = 10.0             # isse kam SINR pe PER 50% se upar
RF_LINK_MARGIN_DB = 6.0          # COMMS_RADIUS pe link margin (tx power isi se calibrate hoti hai)
RF_PER_SLOPE = 0.8               # PER logistic slope (per dB)

SIGNAL_EMA_TAU = 1.0             # s: signal_strength smoothing
SIGNAL_LOST_THRESHOLD = 10       # % : isse neeche
SIGNAL_LOST_TIME = 2.0           # s : itni der tak raha to RTH

GNSS_JAM_RADIUS_FACTOR = 1.5     # GNSS jam range = JAMMER_RADIUS * factor (satellite signal bahut weak hota hai)

# new added parameters for physics and battery management
GRAVITY = 9.8
WIND_STRENGTH = 1.5
WIND_CHANGE_INTERVAL = 4.0
BATTERY_DRAIN_RATE = 0.8       # % per second while flying
BATTERY_LOW_THRESHOLD = 20     # neeche isse RTH trigger hoga
SENSOR_NOISE_MAGNITUDE = 0.05



RL_LEARNING_RATE = 0.1
RL_DISCOUNT = 0.9
RL_EXPLORATION_RATE = 0.2


NETWORK_LATENCY_MIN = 0.1    # seconds
NETWORK_LATENCY_MAX = 0.6
PACKET_LOSS_CHANCE = 0.05   # 5% chance ki sync attempt fail ho jaaye  (BUGFIX: pehle 0.5 = 50% tha, comment 5% bol raha tha)



GNSS_DRIFT_RATE = 0.03          # m/s: INS/VIO velocity-bias ka initial 1-sigma (navigation.py)


# --- Added in bugfix pass ---
MAX_SPEED_FACTOR = 1.5          # drone ki speed DRONE_SPEED * is factor se zyada nahi ho sakti (wind/push/wobble accumulate hoke unbounded na ho)
HEATMAP_DECAY_PER_SEC = 0.25    # stigmergy 'pheromone' evaporation — visits time ke saath ghatte hain
BATTERY_CHARGE_RATE = 4.0          # % per second jab drone 'landed' ho (ground pe charge / battery-swap) — warna low-battery drone kabhi dobara uda hi nahi sakta
STIGMERGY_VISIT_THRESHOLD = 15  # is se zyada (decayed) visits wale cell se drone halka nudge hota hai


# --- Navigation (navigation.py): GNSS-denied localization ---
GNSS_NOISE_SIGMA = 0.10          # m, GNSS horizontal fix noise (1-sigma)
GNSS_RATE_HZ = 10.0
INS_VELOCITY_NOISE = 0.02        # m/sqrt(s): VIO/INS velocity white-noise density (frame-rate independent)
INS_BIAS_INIT_SIGMA = GNSS_DRIFT_RATE   # m/s, power-on velocity bias (1-sigma)
INS_BIAS_RANDOM_WALK = 0.004     # m/s per sqrt(s)
INS_BIAS_CALIB_TAU = 10.0        # s: GNSS ke saath udte hue bias estimate hone ka time-constant
RANGING_NOISE_SIGMA = 0.10       # m, UWB inter-drone ranging
NAV_RANGE_RATE_HZ = 5.0
NAV_MAX_RANGE_PEERS = 3
LANDMARKS = [(14, 0.3, 14), (-14, 0.3, 14)]   # surveyed ground beacons (known position); [] = koi nahi
LANDMARK_RANGE = 7.0
LANDMARK_NOISE_SIGMA = 0.20
LANDMARK_RATE_HZ = 2.0
RELATIVE_SENSING_NOISE = SENSOR_NOISE_MAGNITUDE   # m, vision/radar neighbour-relative measurement noise

# --- Vertical dynamics (physics.apply_gravity_correction) ---
THRUST_TO_WEIGHT = 2.0
ALT_KP = 6.0
ALT_KD = 4.0
ALT_KI = 1.5
BATTERY_THRUST_SAG = 0.12        # battery 0% pe thrust 12% kam
GUST_SIGMA = 0.4                 # m/s^2 vertical turbulence (Ornstein-Uhlenbeck)
GUST_TAU = 1.0                   # s
MAX_SIM_DT = 0.05                # frame hitch pe physics explode na kare

# --- Mode B (single velocity owner: adaptive agent) ---
RL_DECISION_INTERVAL_SEC = 0.75  # s (pehle 45 *frames* tha => frame-rate dependent)
RL_DECISION_JITTER = 0.2         # +-20% per-drone jitter taaki sab ek saath na turn karein


# ===========================================================================
# v3 additions — profiles / nav modes / endurance / ops (nothing above was changed)
# ===========================================================================
# --- Profile (military vs civilian) — see profiles.py. NOTE: "Brain mode A/B" (collective/individual,
#     key 'M') is a different axis from "Profile" (DEFENCE/CIVILIAN build). Both coexist.
BUILD_MODE_DEFAULT = 'FULL'      # 'FULL' | 'DEFENCE' | 'CIVILIAN'  (env SWARMOS_BUILD_MODE overrides; build_variant.py bakes it)

# --- Navigation modes (nav_modes.py) ---
RTK_NOISE_SIGMA = 0.03           # m: GNSS+RTK fix noise (FULL mode: GPS + RTK corrections via internet/gateway)
GNSS_GUARD_GATE = 13.8           # chi2(2 dof) 99.9%: innovation gate vs filter covariance
GNSS_GUARD_DISP_GATE = 18.4      # chi2(2 dof) 99.99%: GNSS-vs-INS/VIO displacement consistency
GNSS_GUARD_WINDOWS = (2.0, 10.0) # s: displacement-consistency horizons (fast + slow spoof)
GNSS_GUARD_HOLD = 15.0           # s: GNSS ignored after spoof flag
GNSS_GUARD_RETRUST_N = 20        # consecutive consistent fixes before GNSS is trusted again
SENSOR_GRADE = {'imu_only': 5.0, 'vio': 1.0, 'tactical': 0.15}   # multiplier on INS_* noise/bias (drift budget model)

# --- Terrain / scene matching (terrain_match.py, TERCOM-style) ---
TERCOM_STEP_M = 25.0             # m of travel between terrain-height samples
TERCOM_SAMPLES = 12              # samples per correlation profile
TERCOM_ALT_SIGMA = 1.0           # m: (baro - radar altimeter) terrain-height noise
TERCOM_MIN_ROUGHNESS = 2.0       # m: profile std below this => ambiguous terrain, skip fix

# --- Ops engine (ops/) ---
OPS_HEARTBEAT_S = 0.2
OPS_HEARTBEAT_MISS = 3           # 3 x 0.2 s = 0.6 s  -> peer declared lost (<1 s)
OPS_BID_BATTERY_W = 0.6          # bid score weights (battery vs distance)
OPS_BID_DISTANCE_W = 0.4
OPS_STANDOFF_M = 6.0             # contain/track ring radius around a threat (non-kinetic)
OPS_RTH_BATTERY = BATTERY_LOW_THRESHOLD
OPS_SWAP_BATTERY = 30.0          # % : proactive battery-rotation threshold (relief launched before RTH)

# --- v4.2: 100-drone minimum separation (boids.py near-field layer + staggered launch) ---------------
MIN_SEPARATION_M = 1.2            # REQUIREMENT: pairwise 3-D distance must never go below this (benchmark gate)
NEAR_MISS_M = 1.0                 # < this = near-miss event (benchmark gate: zero)
SEPARATION_NEAR_RADIUS = 6.0      # short-range repulsion (1/d^2-style) is active inside this radius
SEPARATION_NEAR_GAIN = 14.0       # near-field repulsion gain (far-field SEPARATION_WEIGHT unchanged)
MIN_SEPARATION_TARGET = 2.6       # soft safety clamp target (> MIN_SEPARATION_M leaves margin for sensing noise/lag)
SEPARATION_HORIZON_S = 0.6        # max closing speed = (gap to target)/horizon  (ORCA-style velocity clamp)
RTH_ALTITUDE_OFFSET_M = 5.5        # returning drones cruise this far above their working layer (0 = off)
RTH_CLIMB_FIRST = True             # climb to the return altitude before moving toward home
LAUNCH_PAD_SPACING = 2.2          # m between launch pads (slot grid)
LAUNCH_SLOT_DT = 0.25             # s between consecutive launches inside a wave
LAUNCH_WAVE_SIZE = 10             # drones per wave
LAUNCH_WAVE_DT = 1.0              # extra s between waves
LAYER_COUNT = 4                   # altitude layers: 2x2 checkerboard of pads -> every pad's 8 neighbours sit on a DIFFERENT layer
LAYER_SPACING_M = (FLIGHT_HEIGHT_MAX - FLIGHT_HEIGHT_MIN) / 3.0   # 1.33 m > MIN_SEPARATION_M: cross-layer pairs can never violate
CORNER_STAGGER_GROUPS = 10        # corner-turn staggering groups
CORNER_STAGGER_DT = 0.2           # s turn delay per group at sharp corners
CORNER_TURN_RATE = 1.6            # rad/s max heading change at a corner
BOUNDARY_MARGIN_M = 5.0           # soft-wall: boids steer away from the arena edge inside this margin (no hard bounce pile-ups)
BOUNDARY_GAIN = 10.0
LAYER_CLEAR_M = 1.25              # vertical gap >= this => different altitude layer: no horizontal repulsion/clamp needed (1.33 m layers - 0.08 m hold error)
LAUNCH_PLAN = True                # Drone() spawns on the staggered launch plan (pad grid / altitude layer / slot delay); False = legacy random spawn

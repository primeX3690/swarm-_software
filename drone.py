
from ursina import Entity, Vec3, color, Text
import random
import math
from config import (
    GROUND_SIZE,
    FLIGHT_HEIGHT_MIN,
    FLIGHT_HEIGHT_MAX,
    DRONE_SPEED,
    MODE_A_COLOR,
    TAKEOFF_SPEED,
    LANDING_SPEED,
    BATTERY_LOW_THRESHOLD,
    BATTERY_CHARGE_RATE,
)
from navigation import Navigator, nav_pos


class Drone(Entity):
    def __init__(self, drone_id, swarm_size=None, exit_heading=None):
        # v4.2: staggered launch plan (boids.launch_slot): pad grid + altitude layer + wave/slot delay + exit heading.
        # LAUNCH_PLAN=False (config) keeps the old random spawn.
        import boids as _boids
        from config import SWARM_SIZE as _N, LAUNCH_PLAN
        self._slot = _boids.launch_slot(drone_id, swarm_size or _N, exit_heading) if LAUNCH_PLAN else None
        if self._slot is not None:
            spawn_x, spawn_z = self._slot['pad']
        else:
            spawn_x = random.uniform(-GROUND_SIZE / 2, GROUND_SIZE / 2)
            spawn_z = random.uniform(-GROUND_SIZE / 2, GROUND_SIZE / 2)

        super().__init__(
            model='cube',
            scale=(0.4, 0.15, 0.6),
            color=color.rgba(*MODE_A_COLOR),
            position=(spawn_x, 0.3, spawn_z),
        )

        self.id = drone_id
        self.vehicle_profile = 'QUADCOPTER'
        self.dynamics_6dof = None
        self.attitude = (0.0, 0.0, 0.0)
        self.angular_rates = (0.0, 0.0, 0.0)
        self.acceleration = (0.0, 0.0, 0.0)
        self.ledger  = []

        self.gnss_denied = False
        # BUGFIX: target_flight_height pehle 2 baar random set hota tha — dusri value
        # estimated_position/home_position ki height se match nahi karti thi (RTH galat
        # height pe jaata tha). Ab ek hi jagah set hota hai.
        self.target_flight_height = self._slot['height'] if self._slot else random.uniform(FLIGHT_HEIGHT_MIN, FLIGHT_HEIGHT_MAX)
        # Belief (Navigator se): navigation.update_swarm_navigation() har frame ise update karta hai.
        # Saari navigation (RTH, obstacle, threat, formation, RL) isi belief se chalti hai,
        # true position se nahi — GNSS-denied drift ka ab real asar hota hai.
        self.estimated_position = Vec3(spawn_x, self.target_flight_height, spawn_z)
        self.nav = Navigator(spawn_x, spawn_z)
        self.gnss_jammed = False
        self.nav_error = 0.0
        self.nav_sigma = 0.0
        self.alt_integral = 0.0
        self.gust_z = 0.0
        self.signal_lost_timer = 0.0



        if self._slot:
            self.velocity = Vec3(self._slot['heading'][0], 0, self._slot['heading'][1]) * DRONE_SPEED
        else:
            angle = random.uniform(0, 360)
            self.velocity = Vec3(
                math.cos(math.radians(angle)),
                0,
                math.sin(math.radians(angle)),
            ) * DRONE_SPEED

        self.decision_timer = random.randint(0, 60)
        self.battery = 100.0

        self.state = 'grounded'   # grounded -> takeoff -> flying -> landing -> landed
        self.takeoff_enabled = True
        self.takeoff_delay = self._slot['delay'] if self._slot else random.uniform(0, 2.0)
        self.landing_delay = random.uniform(0, 1.0)

        # from mesh_comms import create_genesis_block
        # self.ledger = [create_genesis_block()]
        # self.mission_data = {'target': None, 'status': 'active'}

        # new added 
        from dag_consensus import ConsensusDAGLedger
        self.dag = ConsensusDAGLedger(owner_id=self.id)
        self.mission_data = {'target': None, 'status' :'active' }
        
        
        self.signal_strength = 100
        self.current_frequency = random.choice([1, 2, 3, 4, 5])
        self.jam_hop_timer = 1.0
        self.home_position = Vec3(spawn_x, self.target_flight_height, spawn_z)

        self.compromised = False

        self.label = Text(
            text=f"D{self.id}",
            parent=self,
            position=(0, 0.6, 0),
            scale=40,
            billboard=True,
            color=color.white,
        )

    def start_landing(self):
        if self.state == 'grounded':
            self.state = 'landed'
        elif self.state in ('flying', 'takeoff', 'rth'):
            self.state = 'landing'


    def _random_heading(self):
        if self._slot:
            self.velocity = Vec3(self._slot['heading'][0], 0, self._slot['heading'][1]) * DRONE_SPEED
        else:
            angle = random.uniform(0, 360)
            self.velocity = Vec3(
                math.cos(math.radians(angle)),
                0,
                math.sin(math.radians(angle)),
            ) * DRONE_SPEED

    def reactivate(self):
        """Landed/landing drone ko dobara udaata hai. True return karta hai agar takeoff shuru hua.
        BUGFIX: (1) landing ke baad velocity (0,0,0) rehti thi, to boids/mode-B mein drone
        udne ke baad hawa mein atak jaata tha — ab naya random heading milta hai.
        (2) low-battery drone ko reactivate karne par wo turant RTH mein chala jaata tha — ab
        battery threshold se upar hone par hi takeoff hota hai."""
        if self.state in ('landed', 'landing'):
            if self.battery <= BATTERY_LOW_THRESHOLD:
                return False
            self.state = 'takeoff'
            self._random_heading()
            return True
        return False


    def start_rth(self):
        if self.state == 'flying':
            self.state = 'rth'

    def _cruise_altitude(self):
        """Working layer, or (while returning home) the same layer lifted above all working traffic."""
        import config
        lift = config.RTH_ALTITUDE_OFFSET_M if getattr(self, 'state', None) == 'rth' else 0.0
        return self.target_flight_height + lift

    def _move_with_6dof(self, dt, wind_force=None):
        from core.dynamics_6dof import Dynamics6DOF, RigidBodyState

        if self.dynamics_6dof is None or self.dynamics_6dof.vehicle_type != self.vehicle_profile:
            yaw = math.atan2(self.velocity.z, self.velocity.x)
            initial = RigidBodyState(
                position=(self.position.x, self.position.y, self.position.z),
                velocity=(self.velocity.x, self.velocity.y, self.velocity.z),
                attitude=(self.attitude[0], self.attitude[1], yaw),
                angular_rates=self.angular_rates,
            )
            self.dynamics_6dof = Dynamics6DOF(self.vehicle_profile, initial)
        else:
            self.dynamics_6dof.state.position = (self.position.x, self.position.y, self.position.z)

        disturbance = wind_force or Vec3(0, 0, 0)
        state = self.dynamics_6dof.step(
            (self.velocity.x, self.velocity.y, self.velocity.z), dt,
            wind_acceleration=(disturbance.x, disturbance.y, disturbance.z),
            target_altitude=Drone._cruise_altitude(self),
        )
        self.position = Vec3(*state.position)
        self.velocity = Vec3(*state.velocity)
        self.attitude = state.attitude
        self.angular_rates = state.angular_rates
        self.acceleration = state.acceleration
        self.motor_thrust_ratio = self.dynamics_6dof.thrust_to_weight
        self.rotation_x = math.degrees(state.attitude[1])
        self.rotation_y = math.degrees(state.attitude[2])
        self.rotation_z = math.degrees(state.attitude[0])



    # def move(self, dt):
    def move(self, dt, wind_force=None, peers=None):
        if self.state == 'destroyed':
            self.label.text = f"D{self.id} | FAILED"
            return

        # --- Grounded: waiting for takeoff ---
        if self.state == 'grounded':
            if self.takeoff_enabled:
                self.takeoff_delay -= dt
                if self.takeoff_delay <= 0:
                    self.state = 'takeoff'
            self.label.text = f"D{self.id} | GROUND"
            return



        if self.state == 'rth':
            # BUGFIX: RTH pehle TRUE position se home ki taraf jaata tha. Ab drone apne belief
            # (estimated_position) se navigate karta hai — GNSS-denied mein drift hone par
            # home se door utarta hai, jaisa real drone karta.
            est = nav_pos(self)
            to_home = Vec3(self.home_position.x - est.x, 0, self.home_position.z - est.z)
            dist = to_home.length()
            self.label.text = f"D{self.id} | RTH (sig:{int(self.signal_strength)}%)"
            if dist > 0.3:
                direction = to_home.normalized()
                self.velocity = Vec3(direction.x * DRONE_SPEED, self.velocity.y, direction.z * DRONE_SPEED)
                import config
                if config.RTH_CLIMB_FIRST and self.y < self._cruise_altitude() - 0.6:
                    self.velocity = Vec3(0, self.velocity.y, 0)       # climb above the traffic before heading home
                if peers:
                    import boids as _guard
                    _guard.safety_pass(self, peers)
                self._move_with_6dof(dt, wind_force)
            else:
                # BUGFIX: pehle yahin seedha 'landed' set ho jaata tha — drone flight height
                # pe hawa mein 'landed' ban jaata tha. Ab proper landing sequence se utarta hai.
                self.state = 'landing'
                self.landing_delay = 0
                self.velocity = Vec3(0, 0, 0)
                self.signal_strength = 100
            return

        # --- Takeoff: rise smoothly to flight height ---
        if self.state == 'takeoff':
            climb = max(0.0, self.target_flight_height - self.y)
            step = TAKEOFF_SPEED * dt
            self.y += min(climb, step)
            self.label.text = f"D{self.id} | TAKEOFF"
            if climb <= step:
                self.velocity.y = 0.0
                self.alt_integral = 0.0
                self.state = 'flying'
            return

        # --- Landing: descend smoothly to ground ---
        if self.state == 'landing':
            self.landing_delay -= dt
            if self.landing_delay > 0:
                self.label.text = f"D{self.id} | HOLD"
                return

            self.velocity *= 0.9
            self.y -= LANDING_SPEED * dt
            self.label.text = f"D{self.id} | LANDING"

            if self.y <= 0.3:
                self.y = 0.3
                self.velocity = Vec3(0, 0, 0)
                self.state = 'landed'
                self.dynamics_6dof = None
                self.attitude = (0.0, 0.0, 0.0)
                self.angular_rates = (0.0, 0.0, 0.0)
                self.rotation_x = self.rotation_y = self.rotation_z = 0.0
            return

        # --- Landed: stay still until reactivated ---
        if self.state == 'landed':
            self.battery = min(100.0, self.battery + BATTERY_CHARGE_RATE * dt)
            self.label.text = f"D{self.id} | LANDED | Bat:{int(self.battery)}%"
            return


        # --- Flying: normal behavior ---
        # (BUGFIX: GNSS-denied 'wobble' hata diya — wo fake tha. Denial ka asar ab navigation
        #  belief ke through aata hai, drone ki physical motion pe random jitter ke through nahi.)
        self._move_with_6dof(dt, wind_force)

        if self.y < FLIGHT_HEIGHT_MIN:
            self.y = FLIGHT_HEIGHT_MIN
            self.velocity.y = max(0.0, self.velocity.y)
        elif self.y > FLIGHT_HEIGHT_MAX:
            self.y = FLIGHT_HEIGHT_MAX
            self.velocity.y = min(0.0, self.velocity.y)

        # BUGFIX: boundary bounce pehle velocity ko har frame flip karta tha jab tak
        # drone bahar hai — drone border pe thar-thar kaampta/atak jaata tha. Ab position
        # clamp + velocity ko andar ki taraf force kiya jaata hai (ek hi baar).
        import boids as _boids
        half = _boids.ARENA_SIZE / 2          # arena follows swarm size (boids.set_arena / config.arena_size)
        if self.x > half:
            self.x = half
            self.velocity.x = -abs(self.velocity.x)
        elif self.x < -half:
            self.x = -half
            self.velocity.x = abs(self.velocity.x)
        if self.z > half:
            self.z = half
            self.velocity.z = -abs(self.velocity.z)
        elif self.z < -half:
            self.z = -half
            self.velocity.z = abs(self.velocity.z)

        # estimated_position ab navigation.update_swarm_navigation() (Kalman filter) set karta hai.

        # BUGFIX: label pehle len(self.ledger) dikhata tha (legacy chain, hamesha 0blk) —
        # ab DAG node count dikhata hai. Compromised status bhi label mein persist karta hai
        # (pehle main.py ka 'COMPROMISED' label agle hi frame overwrite ho jaata tha).
        tag = " | COMPROMISED" if self.compromised else ""
        nav_tag = "" if self.nav.mode == 'GNSS' else f" | DR±{self.nav_error:.1f}m"
        status = getattr(self, 'perception_status', '')
        perception_tag = f"\n{status}" if status else ""
        self.label.text = f"D{self.id} | {self.dag.size()}n | Bat:{int(self.battery)}%{nav_tag}{tag}{perception_tag}"

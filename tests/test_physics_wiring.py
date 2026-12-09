"""Check the live 6DoF wiring, legacy vertical physics, and sensor noise."""
import os, sys, random, statistics
from types import SimpleNamespace
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ursina import Vec3
import config
from physics import apply_gravity_correction, apply_sensor_noise, thrust_factor
from drone import Drone

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')


def _src(name):
    return open(os.path.join(ROOT, name), encoding='utf-8').read()


def test_live_6dof_tracks_z_motion_and_holds_y_altitude():
    drone = SimpleNamespace(
        position=Vec3(0, 4, 0), velocity=Vec3(0, 0, 0), target_flight_height=4.0,
        vehicle_profile='QUADCOPTER', dynamics_6dof=None, attitude=(0.0, 0.0, 0.0),
        angular_rates=(0.0, 0.0, 0.0),
    )
    for _ in range(120):
        drone.velocity.z = 2.0
        Drone._move_with_6dof(drone, 1 / 60)
    assert drone.position.z > 1.0
    assert abs(drone.position.y - drone.target_flight_height) < 0.15
    assert _src('drone.py').count('self._move_with_6dof(dt, wind_force)') == 2
    assert 'apply_sensor_noise(' in _src('navigation.py')


class V:
    def __init__(self, y, target, battery=100.0):
        self.position = Vec3(0, y, 0); self.velocity = Vec3(0, 0, 0)
        self.target_flight_height = target; self.battery = battery


def _run(d, T=12.0, dt=1 / 60):
    ys = []
    for _ in range(int(T / dt)):
        apply_gravity_correction(d, dt)
        d.position = d.position + d.velocity * dt
        ys.append(d.position.y)
    return ys


def test_altitude_step_response_settles_without_big_overshoot():
    random.seed(0)
    d = V(2.0, 5.0)
    ys = _run(d)
    assert abs(ys[-1] - 5.0) < 0.15
    assert max(ys) < 5.0 * 1.15                          # <15% overshoot


def test_low_battery_thrust_sag_is_compensated_by_integral_term():
    random.seed(1)
    assert thrust_factor(100) == 1.0 and thrust_factor(0) < 0.9
    d = V(4.0, 4.0, battery=20.0)
    ys = _run(d, T=20.0)
    tail = ys[-600:]
    assert abs(statistics.mean(tail) - 4.0) < 0.12       # hover hold (sag ke bawajood)
    # integral term ke bina sag steady-state error deta — term active hai
    assert d.alt_integral > 0.05


def test_gust_disturbance_stays_bounded():
    random.seed(2)
    d = V(4.0, 4.0)
    ys = _run(d, T=30.0)
    assert max(abs(y - 4.0) for y in ys) < 0.5
    assert statistics.pstdev(ys) > 1e-4                   # gust ka asar real hai (flat line nahi)


def test_sensor_noise_is_gaussian_with_requested_sigma():
    random.seed(3)
    p = Vec3(1, 3, 1)
    xs = [(apply_sensor_noise(p, sigma=0.2) - p).x for _ in range(20000)]
    assert abs(statistics.mean(xs)) < 0.01 and abs(statistics.pstdev(xs) - 0.2) < 0.01
    assert apply_sensor_noise(p, sigma=0.2).y == p.y      # barometer: vertical noise nahi

"""Compact six-degree-of-freedom rigid-body dynamics and flight controllers."""

import math
from dataclasses import dataclass

import numpy as np

from core.vehicle_profiles import get_profile


_GRAVITY = 9.80665


def _vector(value, name):
    result = np.asarray(value, dtype=float)
    if result.shape != (3,) or not np.all(np.isfinite(result)):
        raise ValueError(f'{name} must contain three finite values')
    return result


def _wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class RigidBodyState:
    position: tuple = (0.0, 0.0, 0.0)
    velocity: tuple = (0.0, 0.0, 0.0)
    attitude: tuple = (0.0, 0.0, 0.0)
    angular_rates: tuple = (0.0, 0.0, 0.0)
    acceleration: tuple = (0.0, 0.0, 0.0)


class Dynamics6DOF:
    """Rigid body simulator with cascaded attitude/rate control.

    Attitude and angular rates use radians and radians/second. World axes are
    X/Z horizontal and Y up; yaw zero points along +X.
    """

    def __init__(self, vehicle_type='QUADCOPTER', state=None):
        self.vehicle_type = str(vehicle_type).upper()
        self.profile = get_profile(self.vehicle_type)
        self.state = state or RigidBodyState()
        self.thrust_to_weight = 1.0
        self._inertia = np.asarray(self.profile.inertia_tensor, dtype=float)
        if self._inertia.shape != (3, 3) or not np.all(np.isfinite(self._inertia)):
            raise ValueError('inertia_tensor must be a finite 3x3 matrix')
        if not np.allclose(self._inertia, self._inertia.T) or np.any(
                np.linalg.eigvalsh(self._inertia) <= 0.0):
            raise ValueError('inertia_tensor must be symmetric positive definite')
        try:
            self._inverse_inertia = np.linalg.inv(self._inertia)
        except np.linalg.LinAlgError as error:
            raise ValueError('inertia_tensor must be invertible') from error
        if (self.profile.mass_kg <= 0.0 or self.profile.drag_coefficient < 0.0 or
                self.profile.wing_area_m2 < 0.0 or self.profile.max_lift_coefficient < 0.0):
            raise ValueError('vehicle mass must be positive; drag, wing area and lift must be non-negative')
        self._rate_integral = np.zeros(3, dtype=float)

    def step(self, target_velocity, dt, wind_acceleration=(0.0, 0.0, 0.0),
             wind_velocity=(0.0, 0.0, 0.0), target_altitude=None):
        """Advance one step, returning state with world position, velocity, attitude, rates."""
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError('dt must be finite and positive')
        desired_velocity = _vector(target_velocity, 'target_velocity')
        wind_accel = _vector(wind_acceleration, 'wind_acceleration')
        wind = _vector(wind_velocity, 'wind_velocity')
        position = _vector(self.state.position, 'state.position')
        velocity = _vector(self.state.velocity, 'state.velocity')
        angles = _vector(self.state.attitude, 'state.attitude')
        rates = _vector(self.state.angular_rates, 'state.angular_rates')
        profile = self.profile
        max_speed = _base_speed() * profile.max_airspeed_factor
        requested_horizontal_speed = float(np.linalg.norm(desired_velocity[[0, 2]]))
        if requested_horizontal_speed > max_speed:
            desired_velocity[[0, 2]] *= max_speed / requested_horizontal_speed

        if profile.can_hover:
            relative_air = velocity - wind
            drag = -profile.drag_coefficient * relative_air * np.linalg.norm(relative_air)
            command_accel = np.clip(
                (desired_velocity - velocity) * 1.8 - drag / profile.mass_kg - wind_accel,
                -5.0, 5.0,
            )
            if target_altitude is not None:
                altitude_error = float(target_altitude) - position[1]
                command_accel[1] = np.clip(2.2 * altitude_error - 1.8 * velocity[1], -4.0, 4.0)
            else:
                command_accel[1] = np.clip(1.8 * (desired_velocity[1] - velocity[1]), -4.0, 4.0)

            yaw_target = angles[2]
            horizontal_command = desired_velocity[[0, 2]]
            if np.linalg.norm(horizontal_command) > 0.15:
                yaw_target = math.atan2(horizontal_command[1], horizontal_command[0])
            forward_accel = command_accel[0] * math.cos(angles[2]) + command_accel[2] * math.sin(angles[2])
            lateral_accel = -command_accel[0] * math.sin(angles[2]) + command_accel[2] * math.cos(angles[2])
            target_angles = np.array((
                np.clip(-math.atan2(lateral_accel, _GRAVITY), -profile.max_bank_rad, profile.max_bank_rad),
                np.clip(-math.atan2(forward_accel, _GRAVITY), -math.radians(35), math.radians(35)),
                yaw_target,
            ))
            angle_error = target_angles - angles
            angle_error[2] = _wrap_angle(angle_error[2])
            rate_target = np.clip(angle_error * np.array((5.0, 5.0, 3.0)), -3.0, 3.0)
            torque = self._rate_torque(rate_target, rates, dt)
            rates = self._integrate_rates(rates, torque, dt)
            angles += rates * dt
            angles[2] = _wrap_angle(angles[2])
            angles[0] = np.clip(angles[0], -profile.max_bank_rad, profile.max_bank_rad)

            roll, pitch, yaw = angles
            up = np.array((
                -math.sin(pitch) * math.cos(yaw) + math.sin(roll) * math.sin(yaw),
                math.cos(pitch) * math.cos(roll),
                -math.sin(pitch) * math.sin(yaw) - math.sin(roll) * math.cos(yaw),
            ))
            required_up = max(0.0, command_accel[1] + _GRAVITY - wind_accel[1] - drag[1])
            thrust = min(profile.mass_kg * 20.0, profile.mass_kg * required_up / max(up[1], 0.25))
            self.thrust_to_weight = thrust / (profile.mass_kg * _GRAVITY)
            force = thrust * up + drag + profile.mass_kg * (wind_accel + np.array((0.0, -_GRAVITY, 0.0)))
            acceleration = force / profile.mass_kg
        else:
            horizontal_speed = float(np.linalg.norm(velocity[[0, 2]]))
            if horizontal_speed < 1e-6:
                horizontal_heading = angles[2]
            else:
                horizontal_heading = math.atan2(velocity[2], velocity[0])
            requested_speed = float(np.linalg.norm(desired_velocity[[0, 2]]))
            target_heading = horizontal_heading
            if requested_speed > 0.1:
                target_heading = math.atan2(desired_velocity[2], desired_velocity[0])
            speed = max(profile.stall_speed, horizontal_speed, profile.stall_speed)
            speed = min(speed, _base_speed() * profile.max_airspeed_factor)
            turn_error = _wrap_angle(target_heading - horizontal_heading)
            turn_rate = np.clip(turn_error / max(0.7, dt), -1.2, 1.2)
            roll_target = np.clip(
                math.atan2(speed * turn_rate, _GRAVITY),
                -profile.max_bank_rad, profile.max_bank_rad,
            )
            target_climb = desired_velocity[1]
            if target_altitude is not None:
                target_climb = np.clip((float(target_altitude) - position[1]) * 0.35, -2.0, 2.0)
            pitch_target = np.clip(math.atan2(target_climb, max(speed, 0.1)),
                                   -math.radians(20), math.radians(20))
            rate_target = np.array((
                np.clip((roll_target - angles[0]) * 3.5, -1.5, 1.5),
                np.clip((pitch_target - angles[1]) * 2.5, -0.8, 0.8),
                np.clip(_GRAVITY * math.tan(roll_target) / max(speed, 0.1), -1.2, 1.2),
            ))
            torque = self._rate_torque(rate_target, rates, dt)
            rates = self._integrate_rates(rates, torque, dt)
            angles += rates * dt
            angles[0] = np.clip(angles[0], -profile.max_bank_rad, profile.max_bank_rad)
            angles[1] = np.clip(angles[1], -math.radians(25), math.radians(25))
            angles[2] = _wrap_angle(angles[2])

            airspeed = max(profile.stall_speed, horizontal_speed)
            speed_error = np.clip(requested_speed - airspeed, -2.0, 2.0)
            along_accel = np.clip(speed_error * 0.8, -1.5, 2.0)
            yaw = angles[2]
            desired_y = np.clip(target_climb - velocity[1], -2.0, 2.0) * 0.8
            heading_vector = np.array((math.cos(yaw), 0.0, math.sin(yaw)))
            relative_air = velocity - wind
            drag = -profile.drag_coefficient * relative_air * np.linalg.norm(relative_air)
            disturbance = wind_accel + drag / profile.mass_kg
            cross_track = np.array((-math.sin(yaw), 0.0, math.cos(yaw)))
            along_disturbance = float(np.dot(disturbance, heading_vector))
            cross_disturbance = float(np.dot(disturbance, cross_track))
            airspeed = np.clip(
                airspeed + (along_accel + along_disturbance) * dt,
                profile.stall_speed, max_speed,
            )
            velocity[0] = airspeed * math.cos(yaw) + cross_track[0] * cross_disturbance * dt
            velocity[2] = airspeed * math.sin(yaw) + cross_track[2] * cross_disturbance * dt
            dynamic_pressure = 0.5 * 1.225 * airspeed * airspeed
            lift_area = dynamic_pressure * profile.wing_area_m2
            required_lift = profile.mass_kg * (_GRAVITY + desired_y) / max(
                math.cos(angles[0]), 0.25,
            )
            lift_coefficient = np.clip(
                required_lift / max(lift_area, 1e-6),
                -profile.max_lift_coefficient, profile.max_lift_coefficient,
            )
            lift_force = lift_area * lift_coefficient
            acceleration = disturbance + np.array((
                0.0, lift_force * math.cos(angles[0]) / profile.mass_kg - _GRAVITY, 0.0,
            ))
            velocity[1] += acceleration[1] * dt

        if profile.can_hover:
            velocity += acceleration * dt
        if not profile.can_hover:
            horizontal = float(np.linalg.norm(velocity[[0, 2]]))
            minimum = profile.stall_speed
            if horizontal < minimum:
                velocity[0] = minimum * math.cos(angles[2])
                velocity[2] = minimum * math.sin(angles[2])
        position += velocity * dt
        self.state = RigidBodyState(
            tuple(float(v) for v in position),
            tuple(float(v) for v in velocity),
            tuple(float(v) for v in angles),
            tuple(float(v) for v in rates),
            tuple(float(v) for v in acceleration),
        )
        return self.state

    def _rate_torque(self, target_rates, rates, dt):
        error = target_rates - rates
        self._rate_integral = np.clip(self._rate_integral + error * dt, -0.5, 0.5)
        inertia_rates = self._inertia @ rates
        gyroscopic = np.cross(rates, inertia_rates)
        desired_alpha = 18.0 * error + 0.8 * self._rate_integral
        return self._inertia @ desired_alpha + gyroscopic

    def _integrate_rates(self, rates, torque, dt):
        inertia_rates = self._inertia @ rates
        angular_accel = self._inverse_inertia @ (torque - np.cross(rates, inertia_rates))
        return rates + angular_accel * dt


def _base_speed():
    from config import DRONE_SPEED
    return float(DRONE_SPEED)

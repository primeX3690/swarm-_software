from ursina import Entity, color
import math
from config import (
    JAMMER_POSITION, JAMMER_RADIUS,
    SIGNAL_EMA_TAU, SIGNAL_LOST_THRESHOLD, SIGNAL_LOST_TIME,
)


def create_jammer_zone():
    """Enemy jammer tower — red translucent sphere (barrage-denial radius, spectrum.py calibration)."""
    return Entity(
        model='sphere',
        scale=JAMMER_RADIUS * 2,
        color=color.rgba(1, 0, 0, 0.25),
        position=JAMMER_POSITION,
    )


def update_signal(drone, dt, spectrum, t, *, rth_on_loss=True):
    """
    Drone ka signal_strength ab RF link budget se aata hai (spectrum.reference_signal_percent:
    current hop channel pe SINR), coin-flip se nahi. Jammer ke saath channel jam ho to
    signal girta hai; AFH/hop se channel bach jaye to signal wapas aata hai. Signal
    Callers opt out of the legacy signal-loss RTH policy for autonomous scenarios.
    """
    target = spectrum.reference_signal_percent(drone.position, t)
    a = 1.0 - math.exp(-dt / SIGNAL_EMA_TAU)
    drone.signal_strength += a * (target - drone.signal_strength)
    drone.signal_strength = max(0.0, min(100.0, drone.signal_strength))
    drone.current_frequency = spectrum.hop_channel(t)
    spectrum.observe_interference(drone.position, t)

    if drone.state == 'flying' and rth_on_loss:
        if drone.signal_strength < SIGNAL_LOST_THRESHOLD:
            drone.signal_lost_timer = getattr(drone, 'signal_lost_timer', 0.0) + dt
            if drone.signal_lost_timer >= SIGNAL_LOST_TIME:
                drone.signal_lost_timer = 0.0
                drone.start_rth()
        else:
            drone.signal_lost_timer = 0.0
    else:
        drone.signal_lost_timer = 0.0

"""
formation_fallback.py — drop-in stand-in for your real formation.py
=====================================================================
Tumhari real `formation.py` is zip mein nahi thi (main.py + benchmark.py usse import karte hain).
Ye file SAME public API deti hai taaki repo bina real file ke bhi chale:

    get_formation_offsets(shape, n) -> [Vec3 offset, ...]   shape: grid|circle|v|expanding_square
    rotate_offset(offset, heading)  -> (rx, rz)
    move_toward_formation(drone, target, dt)                 (drone.move(dt) khud call karta hai)

main.py:  `try: from formation import ... except ImportError: from formation_fallback import ...`
Tumhari real formation.py repo mein hogi to wahi use hoti hai — ye file kuch override nahi karti.
"""
import math
from ursina import Vec3
from config import FORMATION_SPEED

SPACING = 2.5


def get_formation_offsets(shape, n):
    n = max(0, int(n))
    if shape == 'circle':
        r = max(SPACING, SPACING * n / (2 * math.pi))
        return [Vec3(r * math.cos(2 * math.pi * i / n), 0, r * math.sin(2 * math.pi * i / n)) for i in range(n)]
    if shape == 'v':
        out = [Vec3(0, 0, 0)]
        for i in range(1, n):
            k, side = (i + 1) // 2, (1 if i % 2 else -1)
            out.append(Vec3(side * k * SPACING * 0.8, 0, -k * SPACING))
        return out[:n]
    if shape == 'expanding_square':
        out, x, z, step, d = [Vec3(0, 0, 0)], 0, 0, 1, 0
        dirs = [(1, 0), (0, 1), (-1, 0), (0, -1)]
        while len(out) < n:
            for _ in range(2):
                for _ in range(step):
                    x += dirs[d % 4][0]; z += dirs[d % 4][1]
                    out.append(Vec3(x * SPACING, 0, z * SPACING))
                d += 1
            step += 1
        return out[:n]
    cols = max(1, math.ceil(math.sqrt(n)))                     # grid (default)
    rows = math.ceil(n / cols)
    return [Vec3((i % cols - (cols - 1) / 2) * SPACING, 0, (i // cols - (rows - 1) / 2) * SPACING) for i in range(n)]


def rotate_offset(offset, heading):
    c, s = math.cos(heading), math.sin(heading)
    return offset.x * c - offset.z * s, offset.x * s + offset.z * c


def move_toward_formation(drone, target, dt, wind_force=None):
    to = Vec3(target.x - drone.position.x, 0, target.z - drone.position.z)
    dist = to.length()
    if dist > 1e-6:
        speed = min(FORMATION_SPEED, dist / max(dt, 1e-3) * 0.9)   # no overshoot at the slot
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

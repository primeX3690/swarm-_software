"""Select the standalone Ursina app or a receive-only PX4 SITL viewer."""

import argparse
from contextlib import ExitStack
from dataclasses import dataclass
import math
import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import time

from fleet_profiles import mixed_profiles


SIM_MODE = 'STANDALONE'
MAX_VEHICLES = 10
PAD_SPACING_M = 30


def udp_port(drone_id):
    if type(drone_id) is not int or not 0 <= drone_id < MAX_VEHICLES:
        raise ValueError('PX4 instance ID must be an integer from 0 to 9')
    return 14540 + drone_id


def display_pad(drone_id):
    """Gazebo spawn layout from launch_px4_sitl.sh, in Ursina (east, up, north)."""
    return (drone_id % 3) * PAD_SPACING_M, 0.0, (drone_id // 3) * PAD_SPACING_M


@dataclass(frozen=True)
class Telemetry:
    drone_id: int
    system_id: int
    armed: bool | None
    landed_state: int | None
    local_ned: tuple | None
    attitude_deg: tuple | None
    battery_pct: int | None
    gps_fix: int | None
    estimator_flags: int | None

    @property
    def complete(self):
        return all(value is not None for value in (
            self.armed, self.landed_state, self.local_ned, self.attitude_deg,
            self.battery_pct, self.gps_fix, self.estimator_flags,
        ))


class SitlMonitor:
    """Read independent PX4 streams on IPv4 loopback without sending MAVLink packets."""

    def __init__(self, count):
        if type(count) is not int or not 1 <= count <= MAX_VEHICLES:
            raise ValueError(f'PX4 fleet size must be an integer from 1 to {MAX_VEHICLES}')
        from pymavlink.dialects.v20 import common

        self._mav = common
        self._sockets = {}
        self._resources = ExitStack()
        self._samples = [{} for _ in range(count)]
        try:
            for drone_id in range(count):
                listener = self._resources.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
                if hasattr(socket, 'SO_EXCLUSIVEADDRUSE'):
                    listener.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
                listener.bind(('127.0.0.1', udp_port(drone_id)))
                listener.setblocking(False)
                parser = common.MAVLink(None)
                parser.robust_parsing = True
                self._sockets[listener] = drone_id, parser
        except BaseException:
            self._resources.close()
            raise

    def _receive(self, drone_id, message, received_at):
        mav = self._mav
        if (message.get_srcSystem() != drone_id + 1 or
                message.get_srcComponent() != mav.MAV_COMP_ID_AUTOPILOT1):
            return
        kind = message.get_type()
        samples = self._samples[drone_id]
        if kind == 'HEARTBEAT' and message.autopilot == mav.MAV_AUTOPILOT_PX4:
            value = bool(message.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
        elif kind == 'LOCAL_POSITION_NED':
            value = (message.x, message.y, message.z)
            if not all(map(math.isfinite, value)):
                return
        elif kind == 'ATTITUDE':
            value = tuple(map(math.degrees, (message.roll, message.pitch, message.yaw)))
            if not all(map(math.isfinite, value)):
                return
        elif kind in ('BATTERY_STATUS', 'SYS_STATUS'):
            if kind == 'BATTERY_STATUS' and message.id != 0:
                return
            value = message.battery_remaining
            if not 0 <= value <= 100:
                return
        elif kind == 'GPS_RAW_INT':
            value = message.fix_type
        elif kind == 'ESTIMATOR_STATUS':
            value = message.flags
        elif kind == 'EXTENDED_SYS_STATE':
            value = message.landed_state
        else:
            return
        samples[kind] = (received_at, value)

    def poll(self, timeout=0.0):
        """Drain a bounded batch per socket and report only fresh telemetry."""
        readable, _, _ = select.select(tuple(self._sockets), [], [], timeout)
        for listener in readable:
            drone_id, parser = self._sockets[listener]
            for _ in range(128):
                try:
                    datagram, peer = listener.recvfrom(65535)
                except BlockingIOError:
                    break
                if peer[0] == '127.0.0.1':
                    now = time.monotonic()
                    for message in parser.parse_buffer(datagram) or ():
                        self._receive(drone_id, message, now)
        now = time.monotonic()
        snapshots = []
        for drone_id, samples in enumerate(self._samples):
            def fresh(kind, max_age=3.0):
                received_at, value = samples.get(kind, (0.0, None))
                return value if now - received_at <= max_age else None

            armed = fresh('HEARTBEAT')
            battery = fresh('BATTERY_STATUS', 5.0)
            if battery is None:
                battery = fresh('SYS_STATUS')
            snapshots.append(Telemetry(
                drone_id, drone_id + 1, armed, fresh('EXTENDED_SYS_STATE'),
                fresh('LOCAL_POSITION_NED'), fresh('ATTITUDE'), battery,
                fresh('GPS_RAW_INT'), fresh('ESTIMATOR_STATUS'),
            ))
        return snapshots

    def __enter__(self):
        return self

    def __exit__(self, *exc_info):
        self._resources.close()


def view_sitl(monitor, count):
    from ursina import EditorCamera, Entity, Text, Ursina, Vec3, application, camera, color, window
    from heatmap import create_heatmap_grid, render_heatmap, update_heatmap
    from px4_nav_bridge import sim_from_ned
    from pymavlink.dialects.v20.common import (
        ESTIMATOR_POS_HORIZ_ABS, ESTIMATOR_POS_HORIZ_REL,
        MAV_LANDED_STATE_IN_AIR, MAV_LANDED_STATE_ON_GROUND,
    )

    # The viewer uses stock assets. Avoid resolving copies from workspace virtual environments.
    application.asset_folder = application.package_folder
    app = Ursina(title='SwarmOS | PX4 SITL Telemetry', fullscreen=False, development_mode=False)
    window.color = color.rgb32(17, 28, 40)
    pads = {drone_id: Vec3(*display_pad(drone_id)) for drone_id in range(count)}
    center = Vec3(max(p.x for p in pads.values()) / 2, 0, max(p.z for p in pads.values()) / 2)
    span = max(center.x, center.z) * 2 + PAD_SPACING_M * 2
    Entity(model='plane', scale=span, position=center, color=color.rgb32(33, 54, 67))
    editor = EditorCamera(position=center, rotation=(50, 0, 0), zoom_speed=2)
    editor.target_z = camera.z = -span
    banner = Text(text='PX4 SITL | Telemetry', origin=(0, 0), y=0.46)
    hud = Text(x=-0.49, y=0.39, scale=0.85)
    profiles = mixed_profiles(count)
    palette = (color.azure, color.lime, color.orange, color.violet)
    markers = {}
    for drone_id, pad in pads.items():
        tint = palette[drone_id % len(palette)]
        Entity(model='circle', rotation_x=90, position=pad + Vec3(0, 0.01, 0), scale=2, color=tint)
        markers[drone_id] = Entity(model='cube', scale=(1.2, 0.22, 0.8), color=tint, enabled=False)
    cells, visits, cell_size = create_heatmap_grid()
    grid_factor = span / (cell_size * len(cells))
    cell_size *= grid_factor
    for row in cells:
        for cell in row:
            cell.x = center.x + cell.x * grid_factor
            cell.z = center.z + cell.z * grid_factor
            cell.scale *= grid_factor

    class TelemetryView(Entity):
        def __init__(self):
            super().__init__()
            self.origins = {}
            self.next_refresh = 0.0

        def update(self):
            snapshots = monitor.poll()
            now = time.monotonic()
            refresh = now >= self.next_refresh
            rows = []
            for sample in snapshots:
                drone_id = sample.drone_id
                pad, marker = pads[drone_id], markers[drone_id]
                horizontal_ok = (sample.estimator_flags or 0) & (ESTIMATOR_POS_HORIZ_ABS | ESTIMATOR_POS_HORIZ_REL)
                pose_available = sample.local_ned is not None and bool(horizontal_ok)
                local = sim_from_ned(*sample.local_ned) if pose_available else None
                if sample.armed is None:
                    self.origins.pop(drone_id, None)
                if sample.armed is False and sample.landed_state == MAV_LANDED_STATE_ON_GROUND and local is not None:
                    self.origins.setdefault(drone_id, local)
                marker.enabled = sample.armed is not None and local is not None and drone_id in self.origins
                if marker.enabled:
                    marker.position = pad + local - self.origins[drone_id]
                    if sample.attitude_deg is not None:
                        roll, pitch, yaw = sample.attitude_deg
                        marker.rotation = (-pitch, yaw, -roll)
                    if refresh and sample.landed_state == MAV_LANDED_STATE_IN_AIR:
                        update_heatmap(marker.position - center, cells, visits, cell_size)
                if refresh:
                    battery = '--' if sample.battery_pct is None else f'{sample.battery_pct}%'
                    gps = '--' if sample.gps_fix is None else str(sample.gps_fix)
                    ekf = '--' if sample.estimator_flags is None else f'0x{sample.estimator_flags:04x}'
                    status = {None: 'Waiting for heartbeat', True: 'Armed', False: 'Disarmed'}[sample.armed]
                    if sample.armed is not None and not pose_available:
                        status += ' | local pose unavailable'
                    elif sample.armed is not None and drone_id not in self.origins:
                        status += ' | waiting for ground reference'
                    rows.append(f'D{drone_id} {profiles[drone_id].name}  {status}  Battery {battery}  GPS {gps}  EKF {ekf}')
            if refresh:
                banner.text = f'PX4 SITL | {sum(s.complete for s in snapshots)}/{count} reporting'
                hud.text = '\n'.join(rows)
                render_heatmap(cells, visits)
                self.next_refresh = now + 0.2

    TelemetryView()
    app.run()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sim-mode', choices=('STANDALONE', 'SITL'),
                        default=os.environ.get('SIM_MODE', SIM_MODE))
    parser.add_argument('--drones', type=int, choices=range(1, MAX_VEHICLES + 1), default=2,
                        help='number of PX4 instances to monitor in SITL mode')
    args = parser.parse_args(argv)
    if args.sim_mode not in ('STANDALONE', 'SITL'):
        parser.error('SIM_MODE must be STANDALONE or SITL')
    if args.sim_mode == 'STANDALONE':
        entry = Path(__file__).with_name('main.py')
        return subprocess.call([sys.executable, str(entry)], cwd=entry.parent)
    try:
        with SitlMonitor(args.drones) as monitor:
            view_sitl(monitor, args.drones)
    except (ImportError, OSError) as error:
        parser.exit(1, f'Could not start PX4 SITL telemetry: {error}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

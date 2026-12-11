"""Run civilian simulation checks and optionally verify live PX4 telemetry."""

import argparse
from dataclasses import asdict, dataclass, replace
from functools import partial
from itertools import combinations
import json
import math
import os
from pathlib import Path
import time

from fleet_profiles import assign_task, mixed_profiles, simulate_discovery
from sitl_bridge import MAX_VEHICLES, SitlMonitor, display_pad, udp_port


LANDING_TOLERANCE_M = 0.05


def require(condition, description):
    if not condition:
        raise ValueError(description)


def check_discovery():
    members = mixed_profiles(4)
    mesh, shared, replicas = simulate_discovery(members)
    require(mesh.members == {str(drone_id) for drone_id in members}, 'membership differs from the fleet')
    require(shared.size() == len(members) + 1, 'shared DAG is missing join events')
    require(shared.validate_full_dag() and all(dag.validate_full_dag() for dag in replicas.values()),
            'DAG signature or parent validation failed')
    slots = {drone_id: mesh.slot_for(drone_id) for drone_id in members}
    require(len(set(slots.values())) == len(slots), 'TDMA slots overlap')
    assignments = {task: assign_task(members, task, payload_kg=27.5 if task == 'cargo' else 0.0)
                   for task in ('survey', 'sensor', 'relay', 'cargo')}
    require(assignments == {'survey': 0, 'sensor': 1, 'relay': 3, 'cargo': 2}, 'capability routing mismatch')
    require(assign_task(members, 'cargo', payload_kg=30.1) is None, 'overweight cargo was assigned')
    require(assign_task(members, 'relay', unavailable=(3,)) == 1, 'relay role did not fall back to MID')
    return {'members': len(members), 'dag_nodes': shared.size(), 'slots': slots, 'assignments': assignments}


def minimum_segment_distance(a_start, a_end, b_start, b_end):
    """Closest approach over the same time interval for two linear segments."""
    offset = tuple(a - b for a, b in zip(a_start, b_start))
    relative_step = tuple(a - b - gap for a, b, gap in zip(a_end, b_end, offset))
    squared_step = sum(value * value for value in relative_step)
    fraction = 0.0
    if squared_step > 0.0:
        fraction = max(0.0, min(1.0, -sum(a * b for a, b in zip(offset, relative_step)) / squared_step))
    return math.hypot(*(gap + fraction * step for gap, step in zip(offset, relative_step)))


@dataclass(frozen=True)
class LandingSample:
    phase: str
    position: tuple
    pad_lock: bool = False


def landing_error(samples):
    """Measure a recorded touchdown against its original pad using world-space metres."""
    require(len(samples) >= 5, 'landing trace is incomplete')
    require([sample.phase for sample in samples[:3]] == ['ground', 'takeoff', 'rtk_approach']
            and samples[-1].phase == 'touchdown', 'landing stages are missing or out of order')
    require(all(len(sample.position) == 3 and all(map(math.isfinite, sample.position)) for sample in samples),
            'landing coordinates must contain three finite values')
    home, takeoff, approach = (sample.position for sample in samples[:3])
    terminal = samples[3:]
    require(takeoff[1] > home[1] and approach[1] > home[1], 'trace does not show a takeoff and approach')
    require(math.hypot(approach[0] - home[0], approach[2] - home[2]) <= 0.25,
            'RTK approach did not arrive above the assigned pad')
    require(all(sample.phase == 'optical_descent' for sample in terminal[:-1])
            and all(sample.pad_lock for sample in terminal), 'visual pad lock was absent during the terminal phase')
    heights = [sample.position[1] for sample in samples[2:]]
    require(all(upper > lower for upper, lower in zip(heights, heights[1:]))
            and math.isclose(heights[-1], home[1], abs_tol=1e-6), 'trace does not descend to the pad height')
    x, _, z = terminal[-1].position
    error = math.hypot(x - home[0], z - home[2])
    require(error <= LANDING_TOLERANCE_M, f'touchdown error {error:.4f} m exceeds {LANDING_TOLERANCE_M:.2f} m')
    return error


def fixture_track(drone_id):
    """A deterministic civilian test track with a separate ground-truth pad per role."""
    x, _, z = display_pad(drone_id)
    return [
        LandingSample('ground', (x, 0.0, z)),
        LandingSample('takeoff', (x, 2.0, z)),
        LandingSample('rtk_approach', (x + 0.20, 2.0, z - 0.10)),
        LandingSample('optical_descent', (x + 0.06, 0.8, z - 0.04), True),
        LandingSample('optical_descent', (x + 0.03, 0.3, z - 0.03), True),
        LandingSample('touchdown', (x + 0.02, 0.0, z - 0.01), True),
    ]


def check_separation():
    profiles = mixed_profiles(4)
    tracks = {drone_id: fixture_track(drone_id) for drone_id in profiles}
    gaps = []
    for a, b in combinations(tracks, 2):
        for start in range(len(tracks[a]) - 1):
            stop = start + 1
            a_start, a_end = tracks[a][start].position, tracks[a][stop].position
            b_start, b_end = tracks[b][start].position, tracks[b][stop].position
            distance = minimum_segment_distance(a_start, a_end, b_start, b_end)
            # Fixture samples are spaced one second apart.
            required = (profiles[a].radius_at_speed(math.dist(a_start, a_end))
                        + profiles[b].radius_at_speed(math.dist(b_start, b_end)))
            gaps.append(distance - required)
    require(min(gaps) > 0, 'fixture trajectories overlap their separation bubbles')
    require(minimum_segment_distance((0, 1, 0), (10, 1, 0), (10, 1, 0), (0, 1, 0)) == 0,
            'between-sample crossing was missed')
    return {'tracks': len(tracks), 'segment_pairs': len(gaps), 'bubble_overlaps': 0,
            'minimum_clearance_m': round(min(gaps), 3)}


def check_landing():
    errors = [landing_error(fixture_track(drone_id)) for drone_id in mixed_profiles(4)]
    track = fixture_track(0)
    invalid_samples = (
        (len(track) - 1, replace(track[-1], position=(0.04, 0.0, 0.04)), 'touchdown error'),
        (len(track) - 2, replace(track[-2], pad_lock=False), 'visual pad lock'),
    )
    for index, sample, expected in invalid_samples:
        rejected = track.copy()
        rejected[index] = sample
        try:
            landing_error(rejected)
        except ValueError as error:
            require(expected in str(error), f'fixture was rejected for an unexpected reason: {error}')
        else:
            raise ValueError(f'landing evaluator accepted an invalid trace: {expected}')
    return {'touchdowns': len(errors), 'max_radial_error_m': round(max(errors), 6),
            'tolerance_m': LANDING_TOLERANCE_M, 'rejected_invalid_traces': len(invalid_samples)}


def check_sector(spec):
    import plugins
    from ops.headless import make_swarm, run
    from ops.mission_lifecycle import MissionLifecycle, formations_for

    engine, drones = make_swarm(4, seed=31, profile='CIVILIAN')
    mission = plugins.launch(engine, spec.id, profile='CIVILIAN', n_drones=len(drones))
    run(engine, 20)
    formations = formations_for(spec)
    require(formations, 'sector has no formation presets')
    for formation in formations:
        lifecycle = MissionLifecycle()
        lifecycle.start(engine, mission, formation, half=100.0)
        flyers = lifecycle.pre(0.1, drones, launch_pending=False)
        commands = lifecycle.transit_commands(flyers, 0.1)
        require(lifecycle.phase == 'Formation Transit' and commands.keys() == {drone.id for drone in drones},
                f'{formation.name} did not issue transit guidance for all aircraft')
        require(all(math.isfinite(vector.length()) for vector in commands.values())
                and any(math.hypot(vector.x, vector.z) > 0.0 for vector in commands.values()),
                f'{formation.name} returned invalid or stationary transit guidance')
    run(engine, 300)
    completed, total = engine.tasks_progress()
    if mission['kind'] == 'formation_patrol':
        require(any(drone.state == 'flying' for drone in drones), 'no formation aircraft stayed airborne')
    else:
        require(total > 0 and completed == total, f'only {completed}/{total} sector tasks completed')
    require(engine.stats['collisions'] == 0, 'sector simulation reported a collision')
    return {'mission_kind': mission['kind'], 'tasks_completed': completed, 'tasks_total': total,
            'collisions': engine.stats['collisions'], 'formation_presets': [f.name for f in formations]}


def check_civilian_fault(failure):
    from ops.headless import make_swarm, run

    engine, drones = make_swarm(8, seed=5 if failure == 'gps' else 10, profile='CIVILIAN')
    mission = {'kind': 'area_coverage', 'rect': (-100, -60, 100, 60), 'n_strips': 8, 'swath': 10}
    require(engine.upload_mission(mission), 'civilian survey upload failed')
    run(engine, 30)
    if failure == 'gps':
        engine.cut_ground_link(True)
        engine.cut_gps(True)
        run(engine, 220)
        denied = sum(drone.nav_mode == 'DENIED' for drone in drones)
        require(denied > 0, 'no aircraft entered denied mode after the simulated GPS outage')
        details = {'aircraft_in_denied_mode': denied}
    else:
        aircraft_id = '1'
        assigned = set(engine.agents[aircraft_id].my)
        require(assigned, 'no survey task was assigned before the simulated aircraft loss')
        engine.kill(int(aircraft_id))
        run(engine, 300)
        reassigned = sorted({task for task, epoch in engine.metrics['claim_t'] if epoch >= 1} & assigned)
        require(reassigned, 'no task owned by the lost aircraft was reclaimed')
        details = {'lost_aircraft': aircraft_id, 'reassigned_tasks': reassigned}
    require(engine.tasks_progress() == (8, 8), f'survey incomplete after simulated {failure} fault')
    require(engine.stats['collisions'] == 0, f'survey reported a collision after simulated {failure} fault')
    return dict(details, tasks_completed=8, collisions=0)


def check_px4(count, timeout):
    with SitlMonitor(count) as monitor:
        deadline = time.monotonic() + timeout
        while True:
            snapshots = monitor.poll(min(0.25, max(0.0, deadline - time.monotonic())))
            if all(sample.complete for sample in snapshots):
                return {'vehicles': [dict(asdict(sample), udp_port=udp_port(sample.drone_id)) for sample in snapshots]}
            if time.monotonic() >= deadline:
                missing = {
                    udp_port(sample.drone_id): [name for name, value in asdict(sample).items() if value is None]
                    for sample in snapshots if not sample.complete
                }
                raise TimeoutError(f'incomplete PX4 telemetry by UDP port: {missing}')


def collect(name, evidence, check):
    try:
        return {'check': name, 'evidence': evidence, 'status': 'PASS', 'metrics': check()}
    except Exception as error:
        return {'check': name, 'evidence': evidence, 'status': 'FAIL',
                'detail': f'{type(error).__name__}: {error}'}


def civilian_sectors():
    # Set the development mode before discovery so plugins cannot import the defence group.
    os.environ['SWARMOS_BUILD_MODE'] = 'CIVILIAN'
    os.environ.pop('SWARMOS_SECTORS', None)
    import plugins
    import profiles

    require(profiles.build_mode() == 'CIVILIAN', 'the installed package is locked to a non-civilian mode')
    specs = plugins.discover('CIVILIAN')
    require(specs, 'no civilian sectors were discovered')
    return specs


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live', action='store_true', help='also listen for PX4 telemetry on loopback')
    parser.add_argument('--telemetry-only', action='store_true', help='run only the live telemetry check')
    parser.add_argument('--drones', type=int, choices=range(1, MAX_VEHICLES + 1), default=2)
    parser.add_argument('--timeout', type=float, default=45.0, help='PX4 telemetry timeout in seconds')
    parser.add_argument('--report', type=Path, default=Path('sitl_validation_report.json'))
    args = parser.parse_args(argv)
    if not math.isfinite(args.timeout) or args.timeout <= 0.0:
        parser.error('--timeout must be finite and positive')

    results = []
    if not args.telemetry_only:
        try:
            specs = civilian_sectors()
        except Exception as error:
            results.append({'check': 'civilian_sector_discovery', 'evidence': 'standalone',
                            'status': 'FAIL', 'detail': f'{type(error).__name__}: {error}'})
        else:
            for plugin_id, spec in sorted(specs.items()):
                results.append(collect(plugin_id, 'standalone', partial(check_sector, spec)))
        results.extend((
            collect('mixed_fleet_discovery_and_routing', 'in_process_mesh', check_discovery),
            collect('mixed_fleet_separation', 'synthetic_trajectory', check_separation),
            collect('precision_landing_evaluator', 'synthetic_trajectory', check_landing),
            collect('civilian_gps_and_link_outage', 'standalone', partial(check_civilian_fault, 'gps')),
            collect('civilian_survey_task_reassignment', 'standalone', partial(check_civilian_fault, 'aircraft')),
        ))
    live = args.live or args.telemetry_only
    if live:
        results.append(collect('px4_multi_vehicle_telemetry', 'live_loopback_mavlink',
                               partial(check_px4, args.drones, args.timeout)))
    passed = all(result['status'] == 'PASS' for result in results)
    report = {'schema_version': 1, 'status': 'PASS' if passed else 'FAIL',
              'px4_telemetry_requested': live, 'hitl_readiness': 'NOT_ASSESSED', 'checks': results}
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    for result in results:
        print(f"{result['status']:4}  {result['check']}  [{result['evidence']}]")
        if 'detail' in result:
            print(f"      {result['detail']}")
    print(f"{report['status']} | {sum(r['status'] == 'PASS' for r in results)}/{len(results)} checks | {args.report}")
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())

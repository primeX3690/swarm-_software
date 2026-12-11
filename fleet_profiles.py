"""Civilian simulation profiles and an in-process mesh boot exercise."""

from dataclasses import dataclass
from itertools import cycle, islice
from math import isfinite


@dataclass(frozen=True)
class FleetProfile:
    name: str
    safety_radius: float
    payload_capacity_kg: float = 0.0

    def radius_at_speed(self, speed_m_s):
        """Expand the baseline radius by half a second of travel."""
        if not isfinite(speed_m_s) or speed_m_s < 0.0:
            raise ValueError('speed must be finite and nonnegative')
        return self.safety_radius + 0.5 * speed_m_s


SMALL = FleetProfile('SMALL', 3.0)
MID = FleetProfile('MID', 6.0)
HEAVY = FleetProfile('HEAVY', 10.0, payload_capacity_kg=30.0)
HALE_RELAY = FleetProfile('HALE_RELAY', 12.0)
_MIXED_PROFILES = (SMALL, MID, HEAVY, HALE_RELAY)
_TASK_PREFERENCE = {
    'survey': (SMALL, MID),
    'sensor': (MID, HALE_RELAY, SMALL),
    'relay': (HALE_RELAY, MID),
    'cargo': (HEAVY,),
}


def mixed_profiles(count):
    """Return a stable mapping from simulator drone ID to role profile."""
    if type(count) is not int or not 1 <= count <= 100:
        raise ValueError('fleet size must be an integer from 1 to 100')
    return dict(enumerate(islice(cycle(_MIXED_PROFILES), count)))


def assign_task(members, capability, *, unavailable=(), payload_kg=0.0):
    """Choose the preferred available member, or return None if no member qualifies."""
    if capability not in _TASK_PREFERENCE:
        raise ValueError(f'unknown civilian capability {capability!r}')
    if not isfinite(payload_kg) or payload_kg < 0.0:
        raise ValueError('payload must be finite and nonnegative')
    excluded = set(unavailable)
    ordered_ids = sorted(members.keys() - excluded)
    for profile in _TASK_PREFERENCE[capability]:
        if profile.payload_capacity_kg >= payload_kg:
            for drone_id in ordered_ids:
                if members[drone_id] == profile:
                    return drone_id
    return None


def simulate_discovery(members):
    """Automatically join co-located simulated nodes and replicate their signed DAG."""
    from core.mesh_tdma import MeshTDMAScheduler
    from crypto_identity import MissionAuthority
    from dag_consensus import ConsensusDAGLedger

    authority = MissionAuthority()
    ledgers = {drone_id: ConsensusDAGLedger(drone_id, authority) for drone_id in members}
    mesh = MeshTDMAScheduler(trusted_keys={
        drone_id: ledger.identity.public_key for drone_id, ledger in ledgers.items()
    })
    shared = ConsensusDAGLedger(authority=authority)
    for drone_id, ledger in ledgers.items():
        challenge = mesh.begin_join(drone_id)
        proof = mesh.make_join_proof(challenge, ledger.identity)
        if not mesh.complete_join(drone_id, proof):
            raise RuntimeError(f'simulated mesh rejected drone {drone_id}')
        ledger.add_event(f'MESH_JOIN|{drone_id}|{members[drone_id].name}')
        shared.merge(ledger, source_id=drone_id)
    for drone_id, ledger in ledgers.items():
        ledger.merge(shared)
        if ledger.nodes.keys() != shared.nodes.keys():
            raise RuntimeError(f'simulated ledger did not converge for drone {drone_id}')
    return mesh, shared, ledgers

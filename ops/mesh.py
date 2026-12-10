"""ops/mesh.py — decentralized radio mesh + message authentication.

Messages: {id, kind, src, body, ttl, mac, sig}
  * mac  : HMAC-SHA256 with mission GROUP key (HOP_KEY, pre-mission provisioned) — external attacker without key can't forge any message
  * sig  : Ed25519 (drone identity / operator authority) on high-impact kinds (CBAA, THREAT, MISSION, REVOKE) — who said it, non-repudiable
Radio model is range-limited (+ latency, loss). Ground (operator) link is a SEPARATE flag: mesh stays ACTIVE (FHSS) when ground link is JAMMED.
"""
import hmac
import hashlib
import json
import random
from collections import deque

from config import HOP_KEY
from crypto_identity import get_default_authority, verify_signature

SIGNED_KINDS = {'CBAA', 'THREAT', 'MISSION', 'REVOKE', 'REPORT', 'PERCEPTION_SAMPLE', 'INSPECTION',
                'EMERGENCY_BURST', 'SAR_ASSIST'}


def _canon(kind, src, body):
    return json.dumps([kind, str(src), body], sort_keys=True, separators=(',', ':'), default=str).encode()


def make_msg(src_drone, kind, body, ttl=0, msg_id=None, operator=False, group_key=HOP_KEY, authority=None):
    auth = authority or get_default_authority()
    payload = _canon(kind, 'OPERATOR' if operator else src_drone.id, body)
    m = {'id': msg_id or f"{kind}:{'OP' if operator else src_drone.id}:{random.getrandbits(40):x}", 'kind': kind,
         'src': 'OPERATOR' if operator else str(src_drone.id), 'body': body, 'ttl': ttl,
         'mac': hmac.new(group_key, payload, hashlib.sha256).hexdigest(), 'sig': None}
    if kind in SIGNED_KINDS:
        ident = auth._identity if operator else src_drone.dag.identity
        m['sig'] = ident.sign(payload)
    return m


def verify_msg(m, group_key=HOP_KEY, authority=None):
    """(ok, reason)"""
    auth = authority or get_default_authority()
    payload = _canon(m['kind'], m['src'], m['body'])
    if not hmac.compare_digest(m.get('mac') or '', hmac.new(group_key, payload, hashlib.sha256).hexdigest()):
        return False, 'bad-mac'
    if m['kind'] in SIGNED_KINDS:
        if not m.get('sig'):
            return False, 'unsigned'
        pub = auth.trust.authority_public_key if m['src'] == 'OPERATOR' else auth.trust.public_key(m['src'])
        if pub is None:
            return False, 'unknown-author'
        if not verify_signature(pub, payload, m['sig']):
            return False, 'bad-signature'
    return True, 'ok'


class Mesh:
    def __init__(self, comm_range, latency=0.05, loss=0.02, seed=0):
        self.range, self.latency, self.loss = comm_range, latency, loss
        self.rng = random.Random(seed)
        self.q = deque()
        self.t = 0.0
        self.sent = self.delivered = self.dropped = 0

    def broadcast(self, sender_idx, msg, neighbours):
        """neighbours: iterable of drone ids in radio range of sender (computed once per tick by engine)."""
        self.sent += 1
        for dst in neighbours:
            if self.rng.random() < self.loss:
                self.dropped += 1
                continue
            self.q.append((self.t + self.latency * (0.5 + self.rng.random()), dst, msg))

    def due(self, t, *, kinds=None):
        self.t = t
        out = []
        keep = deque()
        while self.q:
            item = self.q.popleft()
            (out if item[0] <= t and (kinds is None or item[2]['kind'] in kinds) else keep).append(item)
        self.q = keep
        self.delivered += len(out)
        return out

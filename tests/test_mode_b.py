"""Mode B: random-walk aur Q-learning ab ladte nahi — velocity ka sirf ek owner."""
import os, sys, re, random
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from ursina import Vec3
import config
from adaptive_agent import apply_adaptive_behavior

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')


class MD:
    def __init__(self, i):
        self.id = i; self.position = Vec3(i * 2.0, 3, 0); self.velocity = Vec3(config.DRONE_SPEED, 0, 0)
        self.state = 'flying'; self.battery = 100.0; self.adaptive_agent = None


def test_main_does_not_call_random_walk_planner():
    src = open(os.path.join(ROOT, 'main.py'), encoding='utf-8').read()
    code = '\n'.join(l for l in src.splitlines() if not l.lstrip().startswith('#'))
    assert re.search(r'\b(?:apply_individual_behavior|mode_b)\b', code) is None
    assert code.count('apply_rl_behavior(') == 1


def test_velocity_only_changes_on_decision_ticks():
    random.seed(0)
    d = MD(0)
    changes, last = 0, None
    for _ in range(60 * 20):                       # 20 s @ 60 fps
        apply_adaptive_behavior(d, None, None, False, False, False, dt=1 / 60)
        v = (round(d.velocity.x, 6), round(d.velocity.z, 6))
        if last is not None and v != last:
            changes += 1
        last = v
    # 'forward' action velocity nahi badalta, par har decision ~0.75s => <= 27 decisions; koi per-frame jitter nahi
    assert changes <= int(20 / (config.RL_DECISION_INTERVAL_SEC * (1 - config.RL_DECISION_JITTER))) + 2


def test_decision_rate_is_frame_rate_independent():
    def decisions(fps):
        random.seed(5)
        d = MD(0); n = 0
        for _ in range(int(30 * fps)):
            before = d.adaptive_agent.episodes_seen if d.adaptive_agent else 0
            apply_adaptive_behavior(d, None, None, False, False, True, dt=1.0 / fps)
            n = d.adaptive_agent.episodes_seen
        return n
    a, b = decisions(30), decisions(120)
    assert abs(a - b) <= 6, (a, b)


def test_exploration_is_inside_the_learning_loop():
    """epsilon-greedy random action = purana random-walk, par Q-update ke saath."""
    random.seed(7)
    d = MD(0)
    for _ in range(60 * 60):
        apply_adaptive_behavior(d, None, None, False, False, True, dt=1 / 60)
    assert d.adaptive_agent.episodes_seen > 40
    assert d.velocity.length() > 0

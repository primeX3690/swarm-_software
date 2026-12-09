"""Own the temporary inputs and display state of one live simulation test."""

from contextlib import ExitStack
from dataclasses import dataclass, field


@dataclass
class Scenario:
    key: str
    name: str
    cleanup: ExitStack
    action: str = ''
    targets: object = None
    live_action: object = None
    update_visuals: list = field(default_factory=list)
    tint: tuple = (1.0, 0.65, 0.16)


class ScenarioController:
    def __init__(self):
        self.active_scenario = None

    def clear(self):
        scenario = self.active_scenario
        self.active_scenario = None
        if scenario is not None:
            scenario.cleanup.close()

    def toggle(self, key, name, activate):
        was_active = self.active_scenario is not None and self.active_scenario.key == key
        self.clear()
        if was_active:
            return False
        with ExitStack() as pending:
            scenario = Scenario(key, name, pending)
            if not activate(scenario):
                return False
            scenario.cleanup = pending.pop_all()
        self.active_scenario = scenario
        return True

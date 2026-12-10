"""
plugins/ — SwarmOS Core + Modular Plugin architecture  (brief point D)
=======================================================================
THREE-LEVEL PRODUCT (v4.2):  core swarm OS  +  profile (CIVILIAN | DEFENCE)  +  ONE sector plugin (+ that sector's custom-AI slot).
`_build_flags.SECTORS` (written by build_variant.py --sector) locks which sector plugins exist/load; other sectors' files are not shipped.
Core (ops/, nav_modes.py, trust.py, dag_*.py ...) kisi group package ko directly import nahi karta;
sirf is registry se milta hai. Group ka folder build mein na ho to import hi fail hoga (build_variant.py isi se separation deta hai).

PluginSpec = ek use-case: mission factory + engine configuration + required drone capabilities + recommended airframes.
"""
import importlib
import os
import pkgutil
from dataclasses import dataclass, field
from typing import Callable

import profiles

REGISTRY = {}


@dataclass
class PluginSpec:
    id: str
    group: str                       # 'civilian' | 'defence'
    title: str
    summary: str
    mission: Callable                # (**params) -> engine mission spec dict
    requires: tuple = ()             # capability tags every selected drone must have (fleet.py)
    optional: tuple = ()
    frames: tuple = ('small_quad',)  # recommended airframes (endurance.CATALOG keys)
    anomaly_kinds: tuple = ()
    configure: Callable = None       # (engine) -> None  (responder slots, standoff, detector ...)
    max_alt_m: float = 120.0         # civil airspace ceiling default (DGCA/FAA-style); defence plugins set their own
    notes: str = ''
    extra: dict = field(default_factory=dict)
    sector: str = ''                 # ONE sellable sector inside the group (agri, mining, railway, ... / surveillance, convoy_security)
    ai_slot: str = ''
    workflow: str = ''               # lazy simulator module and controller class

    def __post_init__(self):
        if self.extra is None:
            self.extra = {}
        self.ai_slot = self.ai_slot or self.extra.get('ai_slot') or f'{self.sector}_ai'
        self.extra.setdefault('ai_slot', self.ai_slot)

    @property
    def ai_model_path(self):
        module = self.mission.__module__.rsplit('.', 1)[-1]
        return os.path.join(os.path.dirname(__file__), self.group, 'models', module, 'best.pt')

    def operational_factory(self):
        if self.group != 'civilian' or not self.workflow:
            return None
        module_name, factory = self.workflow.split('.')
        module = importlib.import_module(f'plugins.{self.group}._workflows.{module_name}')
        return getattr(module, factory)


def register(spec):
    REGISTRY[spec.id] = spec
    return spec


def discover(profile=None):
    """Load only the plugin groups allowed for `profile` (default: build mode). Returns {id: PluginSpec}."""
    enforced_mode = profiles.is_locked() or bool(os.environ.get('SWARMOS_BUILD_MODE'))
    groups = profiles.allowed_groups(profiles.build_mode() if enforced_mode else profile)
    for g in groups:
        try:
            pkg = importlib.import_module(f"plugins.{g}")
        except ImportError:
            continue                                  # group not shipped in this build
        for m in pkgutil.iter_modules(pkg.__path__):
            importlib.import_module(f"plugins.{g}.{m.name}")
    sectors = profiles.allowed_sectors()                  # None = all sectors of the allowed groups (dev/FULL build)
    return {k: v for k, v in REGISTRY.items() if v.group in groups and (sectors is None or v.sector in sectors)}


def get(plugin_id, profile=None):
    found = discover(profile)
    if plugin_id not in found:
        raise KeyError(f"plugin {plugin_id!r} not available in profile {profile or profiles.build_mode()} "
                       f"(available: {sorted(found)})")
    return found[plugin_id]


def launch(engine, plugin_id, profile=None, *, operational=False, **params):
    """Plugin ke mission ko engine pe configure + upload karo. Returns the mission spec used."""
    spec = get(plugin_id, profile)
    if spec.configure:
        spec.configure(engine)
    mission = spec.mission(**params)
    factory = spec.operational_factory() if operational else None
    upload = dict(mission, plugin_id=spec.id)
    if factory is not None:
        upload['members'] = [str(d.id) for d in engine.alive() if d.state != 'landed']
    engine.upload_mission(upload, workflow_factory=factory)
    return mission

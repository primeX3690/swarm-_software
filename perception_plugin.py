"""Classical sensors and optional camera-model adapters for simulation sectors."""

import math
from dataclasses import dataclass
from enum import Enum
from pathlib import Path


class SwarmMode(str, Enum):
    COLLECTIVE = 'DECENTRALIZED SWARM AI'
    EDGE = 'DECENTRALIZED AI SWARM'


@dataclass(frozen=True)
class SensorSnapshot:
    velocity: tuple
    depth_vectors: tuple
    nearest_depth: float | None

    def telemetry(self):
        return {
            'vio': [round(value, 2) for value in self.velocity],
            'depth': [list(vector) for vector in self.depth_vectors],
        }


@dataclass(frozen=True)
class Observation:
    label: str
    sensor: str
    confidence: float
    offset: tuple
    reading: float
    priority: bool


class SectorPerceptionEngine:
    """One instance per drone. Model inference is an explicit frame-based API."""

    def __init__(self, rules=(), model=None, *, diagnostics=()):
        self.rules = dict(rules)
        self.diagnostics = dict(diagnostics)
        self.model = model
        self._previous = None

    def sense(self, position, t, obstacles=(), optical_flow_velocity=None, depth_range=8.0):
        """Sample simulated flow and nearest-surface LiDAR returns in local XYZ."""
        velocity = (0.0, 0.0)
        if optical_flow_velocity is not None:
            velocity = tuple(optical_flow_velocity)
        elif self._previous is not None:
            previous, last_t = self._previous
            if t > last_t:
                velocity = ((position[0] - previous[0]) / (t - last_t),
                            (position[2] - previous[2]) / (t - last_t))
        self._previous = (position, t)
        hits = []
        for center, radius in obstacles:
            delta = tuple(target - origin for target, origin in zip(center, position))
            distance = math.hypot(*delta)
            depth = max(0.0, distance - radius)
            if depth <= depth_range:
                scale = depth / distance if distance else 0.0
                hits.append((depth, tuple(round(value * scale, 2) for value in delta)))
        hits.sort()
        return SensorSnapshot(velocity, tuple(vector for _, vector in hits[:4]), hits[0][0] if hits else None)

    def observe(self, kind, offset, reach, readings=None):
        """Classify a synthetic scene feature inside the drone's sensor footprint."""
        return self._observe(self.rules.get(kind), offset, reach, readings)

    def observe_diagnostic(self, kind, offset, reach, readings=None):
        """Classify a synthetic feature for the simulation display."""
        return self._observe(self.diagnostics.get(kind), offset, reach, readings)

    @staticmethod
    def _observe(rule, offset, reach, readings):
        distance = math.hypot(*offset)
        if rule is None or reach <= 0.0 or distance > reach:
            return None
        label, sensor, priority = rule
        readings = readings or {}
        signal = 1.0 - 0.10 * distance / reach
        if sensor == 'THERMAL':
            # Synthetic apparent temperature for a warm feature against the ambient scene.
            ambient = readings.get('ambient_c', 22.0)
            reading = readings.get('temperature_c', ambient + 15.0 * signal)
            if reading < 30.0 or reading - ambient < 6.0:
                return None
        elif sensor == 'NDVI':
            red, nir = readings.get('red', 0.32), readings.get('nir', 0.42 / signal)
            if red + nir <= 0.0:
                return None
            reading = (nir - red) / (nir + red)
            if reading >= 0.30:
                return None
        elif sensor == 'DEPTH':
            reading = distance
        else:
            # The simulator supplies class signatures as scene metadata instead of camera frames.
            reading = readings.get('contrast', signal)
            signal = min(signal, reading)
            if signal < 0.50:
                return None
        return Observation(label, sensor, signal, offset, reading, priority)

    def detect_frame(self, frame):
        """Run an explicitly loaded camera adapter and return sector-filtered detections."""
        if self.model is None:
            return []
        aliases = {kind: label for kind, (label, _, _) in self.rules.items()}
        labels = {label.lower() for label in aliases.values()}
        from hw.vision import Detection

        found = []
        for detection in self.model.detect(frame):
            raw = detection.label.strip().lower().replace(' ', '_')
            label = aliases.get(raw, raw.upper())
            if label.lower() in labels and math.isfinite(detection.conf) and 0.0 <= detection.conf <= 1.0:
                found.append(Detection(label, detection.conf, detection.box))
        return found


def load_sector_model(sector_name, model_path=None, *, model_loader=None, profile=None):
    """Load an installed simulation sector by name or plugin ID.

    An optional loader takes a Path and returns an object with detect(frame) yielding
    hw.vision.Detection objects. ONNX exports supply their own input/output adapter.
    The existing YOLO backend handles .pt files when its optional runtime is installed.
    """
    import plugins

    name = sector_name.strip().lower()
    specs = plugins.discover(profile)
    matches = [spec for spec in specs.values() if name in (spec.sector, spec.id)]
    if not matches:
        raise ValueError(f'Unknown sector {sector_name!r}')
    if len(matches) > 1:
        raise ValueError(f'Ambiguous sector {sector_name!r}. Use a plugin ID.')
    extra = matches[0].extra
    rules = extra.get('perception', {})
    if model_path is None:
        return SectorPerceptionEngine(rules, diagnostics=extra.get('simulation_diagnostics', {}))
    if not rules:
        raise ValueError(f'Camera models are unavailable for {sector_name!r}')
    path = Path(model_path)
    if path.suffix.lower() not in ('.onnx', '.pt'):
        raise ValueError('Expected .onnx or .pt model weights')
    if not path.is_file() or path.stat().st_size == 0:
        raise FileNotFoundError(f'Model weights are missing or empty: {path}')
    if model_loader is not None:
        model = model_loader(path)
    elif path.suffix.lower() == '.pt':
        from hw.vision import YoloDetector

        model = YoloDetector(str(path), backend='pt')
    else:
        raise ValueError('Supply model_loader for the ONNX export signature')
    if not callable(getattr(model, 'detect', None)):
        raise TypeError('The model adapter must provide detect(frame)')
    return SectorPerceptionEngine(rules, model)

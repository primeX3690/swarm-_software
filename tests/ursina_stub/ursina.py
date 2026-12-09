"""Minimal headless stand-in for the `ursina` package (ONLY used by tests/run_all.py when real
ursina is not installed — e.g. CI / sandbox). It implements just the surface SwarmOS uses:
Vec3 math, Entity attributes, Text, color helpers, time.dt. It never opens a window.
Real ursina on your PC always wins (run_all only adds this folder on ImportError)."""
import math
from collections import defaultdict

held_keys = defaultdict(int)


class Vec3:
    __slots__ = ('x', 'y', 'z')

    def __init__(self, x=0.0, y=0.0, z=0.0):
        if hasattr(x, 'x') and not isinstance(x, (int, float)):
            x, y, z = x.x, x.y, x.z
        elif isinstance(x, (tuple, list)):
            x, y, z = (list(x) + [0, 0, 0])[:3]
        self.x, self.y, self.z = float(x), float(y), float(z)

    def __iter__(self):
        yield self.x; yield self.y; yield self.z

    def __getitem__(self, i):
        return (self.x, self.y, self.z)[i]

    def __add__(self, o):
        o = o if isinstance(o, Vec3) else Vec3(o)
        return Vec3(self.x + o.x, self.y + o.y, self.z + o.z)
    __radd__ = __add__

    def __sub__(self, o):
        o = o if isinstance(o, Vec3) else Vec3(o)
        return Vec3(self.x - o.x, self.y - o.y, self.z - o.z)

    def __rsub__(self, o):
        return Vec3(o) - self

    def __mul__(self, k):
        if isinstance(k, Vec3):
            return Vec3(self.x * k.x, self.y * k.y, self.z * k.z)
        return Vec3(self.x * k, self.y * k, self.z * k)
    __rmul__ = __mul__

    def __truediv__(self, k):
        return Vec3(self.x / k, self.y / k, self.z / k)

    def __neg__(self):
        return Vec3(-self.x, -self.y, -self.z)

    def length(self):
        return math.sqrt(self.x ** 2 + self.y ** 2 + self.z ** 2)

    def normalized(self):
        l = self.length()
        return Vec3(0, 0, 0) if l < 1e-12 else Vec3(self.x / l, self.y / l, self.z / l)

    def dot(self, o):
        return self.x * o.x + self.y * o.y + self.z * o.z

    def __eq__(self, o):
        try:
            return abs(self.x-o[0])<1e-9 and abs(self.y-o[1])<1e-9 and abs(self.z-o[2])<1e-9
        except Exception:
            return False

    __hash__ = None

    def __repr__(self):
        return f"Vec3({self.x:.3f}, {self.y:.3f}, {self.z:.3f})"


class _Color:
    def __init__(self, *c):
        self.c = c


class color:
    @staticmethod
    def rgba(*a): return _Color(*a)
    @staticmethod
    def rgb(*a): return _Color(*a)
    @staticmethod
    def rgb32(*a): return _Color(*a)
    white = red = cyan = orange = yellow = lime = azure = light_gray = black = _Color(1, 1, 1, 1)


class Entity:
    def __init__(self, **kw):
        self.position = Vec3(0, 0, 0)
        self.enabled = True
        self.model = kw.pop('model', None)
        self.color = kw.pop('color', None)
        self.scale = kw.pop('scale', 1)
        self.parent = kw.pop('parent', None)
        pos = kw.pop('position', None)
        if pos is not None:
            self.position = Vec3(pos)
        for k, v in kw.items():
            setattr(self, k, v)

    @property
    def x(self): return self.position.x
    @x.setter
    def x(self, v): self.position = Vec3(v, self.position.y, self.position.z)
    @property
    def y(self): return self.position.y
    @y.setter
    def y(self, v): self.position = Vec3(self.position.x, v, self.position.z)
    @property
    def z(self): return self.position.z
    @z.setter
    def z(self, v): self.position = Vec3(self.position.x, self.position.y, v)

    def look_at(self, *_a, **_k): pass


class Text(Entity):
    def __init__(self, text='', **kw):
        super().__init__(**kw)
        self.text = text


class Button(Text):
    pass


class Mesh:
    def __init__(self, **kw): self.__dict__.update(kw)


class _Time:
    dt = 1 / 60
time = _Time()


class _Cam:
    position = (0, 0, 0)
    rotation_x = 0
    fov = 60
    ui = Entity()
camera = _Cam()


class _Win:
    title = ''
    color = None
    aspect_ratio = 16 / 9
    class fps_counter:
        enabled = True
window = _Win()


class Ursina:
    def __init__(self, **kw): pass
    def run(self): pass


class EditorCamera(Entity): pass


def destroy(e, *a, **k): pass
def invoke(f, *a, **k): pass

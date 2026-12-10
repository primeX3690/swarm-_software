"""Scripted Ursina replay for the Defense training display."""


# Scene coordinates for two authored approaches and their display arcs.
_REPLAY = (
    (
        0.0,
        ((-17, 6, -6), (-11, 6, -6), (-16, 6, -12)),
        ((-8, 5.7, -10), (-7, 6, -8), (-6.7, 6.2, -6), (-7, 6, -4), (-8, 5.7, -2)),
    ),
    (
        2.5,
        ((8, 8, 17), (8, 8, 11), (15, 8, 16)),
        ((4, 7.7, 8), (6, 8, 7), (8, 8.2, 6.7), (10, 8, 7), (12, 7.7, 8)),
    ),
)
_APPROACH_END = 3.0
_DISPLAY_END = 7.0
_DEPARTURE_END = 9.0
_LOOP_DURATION = 14.0


def activate(scenario):
    from ursina import Entity, Mesh, Vec3, color, destroy

    def own_entity(**kwargs):
        entity = Entity(**kwargs)
        scenario.cleanup.callback(destroy, entity)
        return entity

    root = own_entity()
    scenario.targets = tuple
    scenario.action = 'Scripted simulation replay'
    scenes = []
    for begins_at, route, arc in _REPLAY:
        start, pause, end = (Vec3(*point) for point in route)
        contact = own_entity(parent=root, model='cube', scale=(0.44, 0.23, 0.44), rotation_y=45,
                             unlit=True, color=color.rgb32(255, 165, 79))
        trail = own_entity(parent=root, model=Mesh(vertices=route[:2], mode='line', thickness=2),
                           color=color.rgba(1, 0.65, 0.31, 0.45), unlit=True)
        wall = own_entity(parent=root, enabled=False)
        vertices = [(x, y + offset, z) for x, y, z in arc for offset in (-0.9, 0.9)]
        triangles = [(i, i + 2, i + 1) for i in range(0, len(vertices) - 2, 2)]
        triangles += [(i + 1, i + 2, i + 3) for i in range(0, len(vertices) - 2, 2)]
        own_entity(parent=wall, model=Mesh(vertices=vertices, triangles=triangles),
                   color=color.rgba(0.11, 0.82, 0.99, 0.28), double_sided=True, unlit=True)
        for point in arc[::2]:
            own_entity(parent=wall, model='sphere', position=point, scale=0.32,
                       color=color.rgb32(94, 230, 255), unlit=True)
        scenes.append((begins_at, start, pause, end, contact, trail, wall))

    elapsed = 0.0
    display_count = 0

    def update(dt):
        nonlocal elapsed, display_count
        elapsed = (elapsed + dt) % _LOOP_DURATION
        display_count = 0
        for begins_at, start, pause, end, contact, trail, wall in scenes:
            age = elapsed - begins_at
            contact.enabled = 0 <= age < _DEPARTURE_END
            trail.enabled = contact.enabled
            wall.enabled = _APPROACH_END <= age < _DISPLAY_END
            display_count += wall.enabled
            if not contact.enabled:
                continue
            if age < _APPROACH_END:
                contact.position = start + (pause - start) * (age / _APPROACH_END)
            else:
                fraction = max(0, age - _DISPLAY_END) / (_DEPARTURE_END - _DISPLAY_END)
                contact.position = pause + (end - pause) * fraction

    scenario.update_visuals.append(update)
    scenario.live_action = lambda: (
        f'SECTOR: Defense | ACTIVE TEST: {scenario.name} | Blocking {display_count} Intruders'
    )
    update(0.0)
    return True

import math
from ursina import Entity, color
from config import GROUND_SIZE

GRID_RESOLUTION = 10   # kitne cells (10x10 grid) — jitna zyada, utna detailed but heavy


def create_heatmap_grid():
    """
    Ground ko chhote cells mein baant kar ek visit-counter grid banata hai.
    Har cell ek Entity hai jiska color coverage ke hisaab se change hoga.
    """
    cell_size = GROUND_SIZE / GRID_RESOLUTION
    cells = []
    visit_counts = {}

    for row in range(GRID_RESOLUTION):
        cell_row = []
        for col in range(GRID_RESOLUTION):
            x = (col - GRID_RESOLUTION / 2 + 0.5) * cell_size
            z = (row - GRID_RESOLUTION / 2 + 0.5) * cell_size

            cell = Entity(
                model='quad',
                scale=(cell_size * 0.95, cell_size * 0.95),
                rotation_x=90,
                position=(x, 0.05, z),
                color=color.rgba(0, 0, 0, 0),   # shuru mein invisible
            )
            cell_row.append(cell)
            visit_counts[(row, col)] = 0
        cells.append(cell_row)

    return cells, visit_counts, cell_size


def cell_index(x, z, cell_size):
    """World (x, z) -> (row, col). BUGFIX: pehle int() use hota tha jo negative values ko
    zero ki taraf round karta hai (-0.3 -> 0), isse origin ke aas-paas ka cell galat
    chun jaata tha. floor() sahi hai. Grid se bahar ho to None."""
    col = math.floor((x / cell_size) + GRID_RESOLUTION / 2)
    row = math.floor((z / cell_size) + GRID_RESOLUTION / 2)
    if 0 <= row < GRID_RESOLUTION and 0 <= col < GRID_RESOLUTION:
        return row, col
    return None


def record_visit(drone_position, visit_counts, cell_size):
    """Sirf visit count badhata hai (rendering ke bina). Stigmergy aur RL ke 'new cell'
    reward ko heatmap display ON hone par depend nahi karna chahiye."""
    idx = cell_index(drone_position.x, drone_position.z, cell_size)
    if idx is not None:
        visit_counts[idx] += 1
    return idx


def decay_visits(visit_counts, dt, rate):
    """Pheromone evaporation — warna kuch der baad har cell 'zyada visited' ho jaata hai
    aur stigmergy nudge poore map pe constant noise ban jaata hai."""
    factor = max(0.0, 1.0 - rate * dt)
    for key in visit_counts:
        visit_counts[key] *= factor


def render_heatmap(cells, visit_counts, covered=None):
    """Poore grid ka color visit_counts se refresh karta hai (decay ke baad purane cells bhi
    sahi fade hote hain, sirf drone ke neeche wale nahi)."""
    for (row, col), v in visit_counts.items():
        intensity = min(v / 30, 1.0)
        if covered is not None and (row, col) in covered:
            intensity = max(0.16, intensity)
        if intensity < 0.02:
            cells[row][col].color = (
                color.rgba(0.12, 0.40, 0.48, 0.16) if covered is not None else color.rgba(0, 0, 0, 0)
            )
        else:
            cells[row][col].color = color.rgba(intensity, 80 * (1 - intensity) / 255, 40 / 255, 0.47 + intensity * 0.39)


def update_heatmap(drone_position, cells, visit_counts, cell_size, count=True):
    """
    Drone ki current position ke hisaab se uski grid-cell dhoondta hai,
    (count=True ho to) visit count badhata hai, aur cell ka color update karta hai
    (jyada visits = jyada bright/warm color).
    """
    idx = cell_index(drone_position.x, drone_position.z, cell_size)
    if idx is None:
        return
    row, col = idx
    if count:
        visit_counts[idx] += 1
    intensity = min(visit_counts[idx] / 30, 1.0)  # 30 visits = max bright

    # BUGFIX: color.rgba() 0-1 floats leta hai (MODE_A_COLOR jaisa), yahan 0-255 pass ho raha tha
    r = intensity
    g = 80 * (1 - intensity) / 255
    cells[row][col].color = color.rgba(r, g, 40 / 255, 0.47 + intensity * 0.39)



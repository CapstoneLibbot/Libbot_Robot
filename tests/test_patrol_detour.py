import math
from types import SimpleNamespace as NS

from hardware.patrol_detour import is_detour_safe


def grid():
    info = NS(resolution=0.05, width=80, height=80,
              origin=NS(position=NS(x=-2.0, y=-2.0), orientation=NS(z=0.0, w=1.0)))
    data = [0] * (80 * 80)
    data[40 * 80 + 49] = 100  # approximately x=0.45, y=0.0
    return NS(info=info, data=data)


def test_detour_avoids_sonar_arc_and_costmap_obstacle():
    arcs = [(0.15, 0.0, 0.0, 0.30, 0.261799)]
    assert not is_detour_safe([(0, 0), (1, 0)], grid(), arcs)
    assert is_detour_safe([(0, 0), (0, -0.6), (1, -0.6), (1, 0)], grid(), arcs)


def test_detour_rejects_unknown_cells_and_missing_obstacle():
    g = grid()
    g.data[28 * 80 + 50] = -1
    path = [(0, 0), (0, -0.6), (1, -0.6), (1, 0)]
    assert not is_detour_safe(path, g, [(0.15, 0, 0, 0.3, 0.261799)])
    assert not is_detour_safe(path, grid(), [])


def test_rectangle_allows_nearby_wall_but_rejects_unsafe_rotation():
    g = grid()
    g.data = [0] * len(g.data)
    g.data[40 * 80 + 45] = 100  # cell center near (0.275, 0.025)
    distant_sonar = [(1.0, 1.0, 0.0, 0.3, 0.1)]
    assert is_detour_safe([(0, 0, 0), (0, -0.2, 0)], g, distant_sonar)
    assert not is_detour_safe([(0, 0, 0), (0, 0, math.pi / 4)], g, distant_sonar)

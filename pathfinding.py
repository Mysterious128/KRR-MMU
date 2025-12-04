import heapq
from collections import namedtuple
Point = namedtuple('Point', ['x', 'y'])

def neighbors4(p, grid, avoid=None):
    """Return neighbors not blocked by walls/static obstacles or avoid set."""
    res = []
    avoid = avoid or set()
    for dx, dy in [(1,0),(-1,0),(0,1),(0,-1)]:
        nx, ny = p.x + dx, p.y + dy
        if 0 <= nx < grid.width and 0 <= ny < grid.height:
            q = Point(nx, ny)
            # treat walls and static obstacles as blocked
            if q in grid.walls or q in grid.static_obstacles:
                continue
            # treat avoid set as blocked (e.g. moving obstacle positions)
            if q in avoid:
                continue
            res.append(q)
    return res

def heuristic(a, b):
    return abs(a.x - b.x) + abs(a.y - b.y)

def a_star(grid, start, goal, avoid=None):
    """
    A* from start to goal.
    - avoid: optional set of Point to treat as blocked (useful to avoid active moving obstacles)
    Returns list of Points from next-step ... goal (including goal) or [] if no path.
    """
    if start == goal:
        return []

    avoid = avoid or set()
    open_set = []
    heapq.heappush(open_set, (0, start))
    came_from = {}
    gscore = {start: 0}
    fscore = {start: heuristic(start, goal)}

    seen = set([start])
    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.reverse()
            return path

        for nei in neighbors4(current, grid, avoid=avoid):
            tentative_g = gscore[current] + 1
            if nei in gscore and tentative_g >= gscore[nei]:
                continue
            gscore[nei] = tentative_g
            came_from[nei] = current
            f = tentative_g + heuristic(nei, goal)
            heapq.heappush(open_set, (f, nei))
    return []

"""
Grid world implementation with reachability checks for dirt placement.
"""
import random
from collections import namedtuple, deque

Point = namedtuple('Point', ['x', 'y'])

class Grid:
    def __init__(self, width, height, num_static_obstacles=30, num_moving_obstacles=4,
                 num_dirt=20, dirt_respawn_prob=0.01, num_charging=2,
                 start_pos=None, goal_pos=None, charging_pos_list=None, moving_obs_schedule=None):
        self.width = width
        self.height = height
        self.dirt_respawn_prob = dirt_respawn_prob

        # set start early to avoid placement on it
        self.start_pos = Point(start_pos[0], start_pos[1]) if start_pos else None

        self.walls = set()
        self.static_obstacles = set()
        self.moving_obstacles = {}   # id -> {pos:Point, active:bool, spawn_at:int}
        self.dirt = set()
        self.charging = set()
        self.goal = None

        # walls on borders
        for x in range(width):
            self.walls.add(Point(x, 0))
            self.walls.add(Point(x, height-1))
        for y in range(height):
            self.walls.add(Point(0, y))
            self.walls.add(Point(width-1, y))

        # static obstacles (random)
        attempts = 0
        while len(self.static_obstacles) < num_static_obstacles and attempts < num_static_obstacles * 20:
            p = Point(random.randrange(1, width-1), random.randrange(1, height-1))
            if p in self.static_obstacles or p == self.start_pos:
                attempts += 1
                continue
            self.static_obstacles.add(p)

        # moving obstacles (random)
        for i in range(num_moving_obstacles):
            p = self._random_free_cell(avoid_reachability_check=True)
            if p:
                self.moving_obstacles[i] = {'pos': p, 'active': True, 'spawn_at': 0}

        # dirt (only place reachable dirt)
        for _ in range(num_dirt):
            p = self._random_free_cell()
            if p and self._is_reachable_from_start(p):
                self.dirt.add(p)

        # charging stations
        if charging_pos_list:
            for c in charging_pos_list:
                p = Point(c[0], c[1])
                if p != self.start_pos:
                    self.charging.add(p)
        else:
            for _ in range(num_charging):
                p = self._random_free_cell()
                if p:
                    self.charging.add(p)

        # goal door
        if goal_pos:
            self.goal = Point(goal_pos[0], goal_pos[1])
        else:
            self.goal = self._random_free_cell()

        self.initial_dirt_count = len(self.dirt)
        self.cleaned_all_and_goal_enabled = True
        self.step_count = 0

    def _random_free_cell(self, avoid_reachability_check=False):
        # returns a free Point not in walls/static_obstacles/moving/dirt/charging/start/goal
        attempts = 0
        while attempts < 1000:
            p = Point(random.randrange(1, self.width-1), random.randrange(1, self.height-1))
            if p in self.walls or p == self.start_pos or p == self.goal:
                attempts += 1
                continue
            if p in self.static_obstacles or any(d['active'] and d['pos'] == p for d in self.moving_obstacles.values()) or p in self.dirt or p in self.charging:
                attempts += 1
                continue
            # optionally skip reachability check (for obstacle placement)
            return p
        return None

    def _is_reachable_from_start(self, target):
        """BFS from start position to target avoiding walls and static obstacles.
           If start_pos not set, assume reachable."""
        if not getattr(self, 'start_pos', None):
            return True
        start = self.start_pos
        if start == target:
            return True
        visited = set()
        q = deque([start])
        visited.add(start)
        while q:
            cur = q.popleft()
            for dx, dy in [(1,0),(-1,0),(0,1),(0,-1)]:
                nxt = Point(cur.x+dx, cur.y+dy)
                if not (0 <= nxt.x < self.width and 0 <= nxt.y < self.height):
                    continue
                if nxt in visited:
                    continue
                if nxt in self.walls or nxt in self.static_obstacles:
                    continue
                if any(d['active'] and d['pos'] == nxt for d in self.moving_obstacles.values()):
                    # treat active moving obstacles as blocked for reachability
                    continue
                visited.add(nxt)
                if nxt == target:
                    return True
                q.append(nxt)
        return False

    def spawn_dirt_random(self):
        # dirt appears only on cells reachable from start (rarely)
        for x in range(1, self.width-1):
            for y in range(1, self.height-1):
                p = Point(x, y)
                if p in self.dirt or p in self.static_obstacles or any(d['active'] and d['pos'] == p for d in self.moving_obstacles.values()) or p in self.charging or p == self.goal or p == self.start_pos:
                    continue
                if random.random() < self.dirt_respawn_prob:
                    # add only if reachable
                    if self._is_reachable_from_start(p):
                        self.dirt.add(p)

    def step_moving_obstacles(self, move_prob=0.7, current_step=0):
        # activate scheduled obstacles if spawn times used
        for oid, info in list(self.moving_obstacles.items()):
            if not info.get('active') and info.get('spawn_at', 0) <= current_step:
                info['active'] = True
        self.step_count = current_step

    def is_goal_reached(self, pos):
        # must have cleaned all dirt
        if len(self.dirt) == 0:
            return pos == self.goal
        return False

    def robot_hits_obstacle(self, pos):
        if pos in self.walls or pos in self.static_obstacles or any(d['active'] and d['pos'] == pos for d in self.moving_obstacles.values()):
            return True
        return False

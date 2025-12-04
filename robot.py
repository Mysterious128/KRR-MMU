from collections import namedtuple
from pathfinding import a_star
Point = namedtuple('Point', ['x', 'y'])

class Robot:
    def __init__(self,
                 grid,
                 battery_max=100,
                 mode='astar',
                 start_pos=None,
                 q_agent=None,
                 charge_duration_secs=6,
                 frame_per_move=6,
                 fps=30,
                 vision_range=3):
        """
        - grid: Grid instance
        - battery_max: battery scale (e.g. 100)
        - charge_duration_secs: how many *real seconds* to reach full charge (approx)
        - frame_per_move,fps: used to convert seconds -> number of act() ticks (charging ticks)
        - vision_range: Manhattan radius robot can "see" active moving obstacles and replan
        """
        self.grid = grid

        # start position selection
        if start_pos:
            self.pos = Point(start_pos[0], start_pos[1])
        elif getattr(grid, 'start_pos', None):
            self.pos = grid.start_pos
        else:
            self.pos = self.grid._random_free_cell() or Point(1, 1)

        self.battery_max = battery_max
        self.battery = battery_max
        self.path = []
        self.state = 'cleaning'
        self.mode = mode
        self.q_agent = q_agent

        # timing/charging
        self.charge_duration_secs = charge_duration_secs
        self.frame_per_move = frame_per_move
        self.fps = fps
        # how many act() calls correspond to the charge duration (approx)
        self._charge_ticks_total = max(1, int(self.charge_duration_secs * (self.fps / max(1, self.frame_per_move))))
        self._charging_ticks_remaining = 0

        # perception
        self.vision_range = vision_range

        # store last target so we can resume after charging
        self._last_target = None

    def _manhattan(self, a, b):
        return abs(a.x - b.x) + abs(a.y - b.y)

    def _nearest(self, collection):
        if not collection:
            return None
        return min(collection, key=lambda p: abs(p.x - self.pos.x) + abs(p.y - self.pos.y))

    def _active_moving_positions(self):
        """Return a set of Points currently occupied by active moving obstacles."""
        return set(info['pos'] for info in self.grid.moving_obstacles.values() if info.get('active'))

    def act(self, current_frame=0):
        """
        Called every FRAME_PER_MOVE frames by main loop.
        Returns:
            'ok' | 'collided' | 'charging'
        """
        # publish for drawing
        self.grid.robot_pos = self.pos

        # If currently charging, consume one charge tick and increment battery
        if self._charging_ticks_remaining > 0:
            self._charging_ticks_remaining -= 1
            # increase battery per charging tick
            per_tick = max(1, int(self.battery_max / max(1, self._charge_ticks_total)))
            self.battery = min(self.battery_max, self.battery + per_tick)
            # finished charging?
            if self._charging_ticks_remaining == 0:
                # ensure full battery
                self.battery = self.battery_max
                # after finishing charging, clear last path so we replan and resume to previous target
                self.path = []
            return 'charging'

        # normal move tick: drain battery by 1 unit
        self.battery -= 1

        # if standing on dirt, clean
        if self.pos in self.grid.dirt:
            self.grid.dirt.remove(self.pos)

        # decide target
        if self.battery <= int(self.battery_max * 0.20) and self.grid.charging:
            target = self._nearest(self.grid.charging)
            # remember last target to resume after charge
            self._last_target = target
            self.state = 'charging'
        elif len(self.grid.dirt) > 0:
            target = self._nearest(self.grid.dirt)
            self._last_target = target
            self.state = 'cleaning'
        else:
            target = self.grid.goal
            self._last_target = target
            self.state = 'to_goal'

        if not target:
            return 'ok'

        # plan if needed
        if not self.path or self.path[-1] != target:
            # when planning, ask A* to avoid cells currently occupied by active moving obstacles
            avoid = self._active_moving_positions()
            self.path = a_star(self.grid, self.pos, target, avoid=avoid)

        # If path planning failed (no path), stop here and return ok (next tick may try again)
        if not self.path:
            return 'ok'

        # BEFORE moving, check for moving obstacles that are on the planned path:
        active_positions = self._active_moving_positions()

        # check each future path cell
        for idx, cell in enumerate(self.path):
            if cell in active_positions:
                dist = self._manhattan(self.pos, cell)
                # immediate next cell
                if idx == 0:
                    # if the obstacle is within vision_range, robot *sees* it and should replan -> collision avoided
                    if dist <= self.vision_range:
                        # replan avoiding active positions
                        avoid = active_positions.copy()
                        new_path = a_star(self.grid, self.pos, target, avoid=avoid)
                        # if replan found alternative route, use it; otherwise collision will occur when it moves
                        if new_path:
                            self.path = new_path
                            return 'ok'
                        else:
                            # no alternative -> robot must attempt to step; this will mean immediate collision
                            self.pos = cell  # move into collision position for clarity
                            return 'collided'
                    else:
                        # obstacle popped into next cell outside vision -> robot didn't see it -> collision
                        self.pos = cell
                        return 'collided'
                else:
                    # obstacle lies later in path: if within vision_range then replan now, otherwise ignore for now
                    if dist <= self.vision_range:
                        avoid = active_positions.copy()
                        new_path = a_star(self.grid, self.pos, target, avoid=avoid)
                        if new_path:
                            self.path = new_path
                            return 'ok'
                        else:
                            # cannot replan; let the robot continue — it may collide later
                            return 'ok'
                    else:
                        # obstacle beyond vision and not immediate next: robot won't react now
                        pass

        # If we reach here, path is clear (at least within vision). Move one step
        nextp = self.path.pop(0)

        # Safety check collisions again (static walls/obstacles)
        if nextp in self.grid.walls or nextp in self.grid.static_obstacles:
            self.pos = nextp
            return 'collided'
        if nextp in active_positions:
            # If for some reason a moving obstacle still occupies the cell (race), treat collision
            self.pos = nextp
            return 'collided'

        # move into the next cell
        self.pos = nextp

        # if arrived on charging station -> start charging ticks
        if self.pos in self.grid.charging and self.state == 'charging':
            # compute charge ticks based on fps/frame_per_move, update internal counters
            self._charge_ticks_total = max(1, int(self.charge_duration_secs * (self.fps / max(1, self.frame_per_move))))
            self._charging_ticks_remaining = self._charge_ticks_total
            # small instantaneous top-up for user feedback
            self.battery = min(self.battery_max, self.battery + int(self.battery_max * 0.05))
            return 'charging'

        return 'ok'

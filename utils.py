import pygame
import random
from collections import namedtuple
Point = namedtuple('Point', ['x', 'y'])

CONFETTI = []

# Attempt to load icons (optional). If files robot.png, charger.png, door.png exist in project root they will be used.
def load_image_safe(path, size=None):
    try:
        img = pygame.image.load(path).convert_alpha()
        if size:
            img = pygame.transform.smoothscale(img, size)
        return img
    except Exception:
        return None

# We'll lazily load images when first drawing
_loaded_assets = {'robot': None, 'charger': None, 'door': None}

def _ensure_assets(cell_size):
    if _loaded_assets['robot'] is None:
        _loaded_assets['robot'] = load_image_safe('robot.png', (cell_size*3//4, cell_size*3//4))
    if _loaded_assets['charger'] is None:
        _loaded_assets['charger'] = load_image_safe('charger.png', (cell_size, cell_size))
    if _loaded_assets['door'] is None:
        _loaded_assets['door'] = load_image_safe('door.png', (cell_size, cell_size))

def draw_grid(screen, grid, cell_size):
    _ensure_assets(cell_size)

    # grid lines
    for x in range(grid.width):
        for y in range(grid.height):
            rect = pygame.Rect(x*cell_size, y*cell_size, cell_size, cell_size)
            pygame.draw.rect(screen, (50,50,50), rect, 1)

    # walls
    for p in grid.walls:
        rect = pygame.Rect(p.x*cell_size, p.y*cell_size, cell_size, cell_size)
        pygame.draw.rect(screen, (10,10,10), rect)

    # static obstacles
    for p in grid.static_obstacles:
        rect = pygame.Rect(p.x*cell_size, p.y*cell_size, cell_size, cell_size)
        pygame.draw.rect(screen, (120,60,60), rect)

    # moving obstacles
    for mob in grid.moving_obstacles.values():
        if mob.get('active'):
            p = mob['pos']
            rect = pygame.Rect(p.x*cell_size, p.y*cell_size, cell_size, cell_size)
            pygame.draw.rect(screen, (180,50,50), rect)

    # dirt
    for p in grid.dirt:
        cx = p.x*cell_size + cell_size//2
        cy = p.y*cell_size + cell_size//2
        pygame.draw.circle(screen, (200,180,0), (cx, cy), max(4, cell_size//6))

    # charging stations: draw charger icon if available
    font = pygame.font.SysFont(None, cell_size//2)
    for p in grid.charging:
        rect = pygame.Rect(p.x*cell_size, p.y*cell_size, cell_size, cell_size)
        if _loaded_assets['charger']:
            screen.blit(_loaded_assets['charger'], rect.topleft)
        else:
            pygame.draw.rect(screen, (50,180,50), rect)
            txt = font.render("C", True, (0,0,0))
            screen.blit(txt, (p.x*cell_size + cell_size//4, p.y*cell_size + cell_size//6))

    # start (S)
    if getattr(grid, 'start_pos', None):
        p = grid.start_pos
        txt = font.render("S", True, (255,255,255))
        screen.blit(txt, (p.x*cell_size + cell_size//4, p.y*cell_size + cell_size//6))

    # goal (draw door icon if available)  <-- left unchanged as requested
    if getattr(grid, 'goal', None):
        p = grid.goal
        rect = pygame.Rect(p.x*cell_size, p.y*cell_size, cell_size, cell_size)
        if _loaded_assets['door']:
            screen.blit(_loaded_assets['door'], rect.topleft)
        else:
            pygame.draw.rect(screen, (70,130,180), rect)
            txt = font.render("G", True, (255,255,255))
            screen.blit(txt, (p.x*cell_size + cell_size//4, p.y*cell_size + cell_size//6))

    # Draw planned path as dashed line starting from robot position through grid.robot_path
    if hasattr(grid, 'robot_path') and grid.robot_path:
        # start at robot center
        if hasattr(grid, 'robot_pos') and grid.robot_pos:
            sx = grid.robot_pos.x * cell_size + cell_size//2
            sy = grid.robot_pos.y * cell_size + cell_size//2
        else:
            first = grid.robot_path[0]
            sx = first.x * cell_size + cell_size//2
            sy = first.y * cell_size + cell_size//2

        dash_len = 8
        gap_len = 6
        px, py = sx, sy
        for step in grid.robot_path:
            nx = step.x * cell_size + cell_size//2
            ny = step.y * cell_size + cell_size//2
            dx = nx - px
            dy = ny - py
            dist = max(1, int((dx*dx + dy*dy)**0.5))
            vx = dx / dist
            vy = dy / dist
            seg_pos = 0
            draw_seg = True
            while seg_pos < dist:
                seg = dash_len if draw_seg else gap_len
                seg_end = min(dist, seg_pos + seg)
                sx_seg = int(px + vx * seg_pos)
                sy_seg = int(py + vy * seg_pos)
                ex_seg = int(px + vx * seg_end)
                ey_seg = int(py + vy * seg_end)
                if draw_seg:
                    pygame.draw.line(screen, (200,200,200), (sx_seg, sy_seg), (ex_seg, ey_seg), 2)
                seg_pos = seg_end
                draw_seg = not draw_seg
            # marker for each step
            pygame.draw.circle(screen, (220,220,220), (nx, ny), 3)
            px, py = nx, ny

    # Robot drawing: single, centered draw (removed duplicates and ensured it's outside the goal block)
    if hasattr(grid, 'robot_pos') and grid.robot_pos:
        p = grid.robot_pos

        # cell top-left
        cell_x = p.x * cell_size
        cell_y = p.y * cell_size

        robot_img = _loaded_assets.get('robot')

        if robot_img:
            # center robot sprite inside the cell
            img_w, img_h = robot_img.get_width(), robot_img.get_height()
            draw_x = cell_x + (cell_size - img_w) // 2
            draw_y = cell_y + (cell_size - img_h) // 2
            screen.blit(robot_img, (draw_x, draw_y))
        else:
            # fallback icon centered
            icon_w = cell_size * 3 // 4
            icon_h = cell_size * 3 // 4
            rect_robot = pygame.Rect(
                cell_x + (cell_size - icon_w)//2,
                cell_y + (cell_size - icon_h)//2,
                icon_w,
                icon_h
            )
            pygame.draw.ellipse(screen, (240,100,100), rect_robot)
            # small eye for character
            eye_r = max(2, cell_size//12)
            pygame.draw.circle(screen, (255,255,255), (rect_robot.centerx, rect_robot.top + icon_h//6), eye_r)

        # battery bar (5 bars above the robot cell)
        ticks = 5
        tick_w = (cell_size - 8) // ticks
        prop = getattr(grid, 'robot_battery_prop', 0)
        for i in range(ticks):
            bx = cell_x + 4 + i * tick_w
            by = cell_y - 12     # keep above the cell
            filled = (i / ticks) < prop
            color = (50,200,50) if filled else (60,60,60)
            pygame.draw.rect(screen, color, (bx, by, tick_w - 2, 6))


def draw_confetti_init(width, height, count=150):
    global CONFETTI
    CONFETTI = []
    for _ in range(count):
        CONFETTI.append({
            "x": random.randint(0, width),
            "y": random.randint(-height//2, 0),
            "speed": random.uniform(2, 6),
            "size": random.randint(3, 6),
            "color": (random.randint(50,255), random.randint(50,255), random.randint(50,255))
        })


def draw_confetti(screen):
    global CONFETTI
    for c in CONFETTI:
        c["y"] += c["speed"]
        if c["y"] > screen.get_height():
            c["y"] = random.randint(-screen.get_height()//2, -10)
            c["x"] = random.randint(0, screen.get_width())
        pygame.draw.circle(screen, c["color"], (int(c["x"]), int(c["y"])), c["size"])


def draw_text_center(screen, text, size=48, color=(255,255,255)):
    font = pygame.font.SysFont(None, size)
    surf = font.render(text, True, color)
    rect = surf.get_rect(center=(screen.get_width()//2, screen.get_height()//2))
    screen.blit(surf, rect)

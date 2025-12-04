import sys
import pygame
import time
from grid import Grid
from robot import Robot
from pathfinding import a_star
from utils import draw_grid, draw_confetti_init, draw_confetti, draw_text_center

# Configuration
GRID_W, GRID_H = 16, 12
CELL_SIZE = 48
FPS = 30
FRAME_PER_MOVE = 6            # robot moves once every FRAME_PER_MOVE frames
NUM_DIRT = 8
NUM_STATIC_OBS = 20
NUM_MOVING_OBS = 3
BATTERY_MAX = 100             # battery 0..100 (%)
CHARGING_STATIONS = 2

# Random placement if None
START_POS = None
GOAL_POS = None
CHARGING_POS = None

# Dirt respawn probability (very rare)
DIRT_PROB_RESPAWN = 0.00005

# Charging time (seconds)
CHARGE_DURATION_SECS = 6

# End-screen auto-close (seconds)
END_SCREEN_SECONDS = 5


def main():
    pygame.init()
    screen = pygame.display.set_mode((GRID_W * CELL_SIZE, GRID_H * CELL_SIZE))
    pygame.display.set_caption("AI Robot Vacuum Simulation")
    clock = pygame.time.Clock()
    small_font = pygame.font.SysFont(None, 22)

    grid = Grid(GRID_W, GRID_H,
                num_static_obstacles=NUM_STATIC_OBS,
                num_moving_obstacles=NUM_MOVING_OBS,
                num_dirt=NUM_DIRT,
                dirt_respawn_prob=DIRT_PROB_RESPAWN,
                num_charging=CHARGING_STATIONS,
                start_pos=START_POS,
                goal_pos=GOAL_POS,
                charging_pos_list=CHARGING_POS)

    # create robot once and pass frame_per_move and fps so robot knows timing
    robot = Robot(grid,
                  battery_max=BATTERY_MAX,
                  mode='astar',
                  start_pos=START_POS,
                  charge_duration_secs=CHARGE_DURATION_SECS,
                  frame_per_move=FRAME_PER_MOVE,
                  fps=FPS,
                  vision_range=3)

    # Print world coordinates
    print("=== WORLD COORDINATES ===")
    print(f"Start (S): {robot.pos}")
    print(f"Goal  (G): {grid.goal}")
    print(f"Charging stations (C): {sorted(list(grid.charging))}")
    print(f"Static obstacles (count={len(grid.static_obstacles)}): {sorted(list(grid.static_obstacles))}")
    print("Moving obstacles (active positions):")
    for mid, info in grid.moving_obstacles.items():
        print(f"  id={mid} pos={info['pos']} active={info.get('active', False)}")

    if grid.dirt:
        tgt = robot._nearest(grid.dirt)
    else:
        tgt = grid.goal
    if tgt:
        path = a_star(grid, robot.pos, tgt)
        print("Initial planned path (next-step ... goal):")
        print([(p.x, p.y) for p in path])

    running = True
    frames = 0
    end_reason = None
    won = False

    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

        # update moving obstacles (stationary unless move_prob>0)
        grid.step_moving_obstacles(move_prob=0.0, current_step=frames)

        # Robot acts every FRAME_PER_MOVE frames
        if frames % FRAME_PER_MOVE == 0:
            result = robot.act(current_frame=frames)  # 'ok'/'charging'/'collided'
            if result == 'collided':
                end_reason = "Game Over: Robot collided!"
                won = False
                running = False
                break

        # dirt respawn (very rare)
        grid.spawn_dirt_random()

        # check battery
        if robot.battery <= 0:
            end_reason = "Game Over: Battery depleted!"
            won = False
            running = False
            break

        # win condition
        if grid.is_goal_reached(robot.pos) and grid.cleaned_all_and_goal_enabled:
            end_reason = "You Win! Robot reached the goal!"
            won = True
            running = False
            break

        # expose robot for drawing and planned path
        grid.robot_obj = robot
        grid.robot_pos = robot.pos
        grid.robot_battery_prop = robot.battery / robot.battery_max if robot.battery_max > 0 else 0
        grid.robot_path = robot.path

        # draw
        screen.fill((30, 30, 30))
        draw_grid(screen, grid, CELL_SIZE)

        # HUD: show battery percent
        battery_pct = int(max(0, min(100, (robot.battery / robot.battery_max) * 100)))
        stats = [f"Frames: {frames}", f"Battery: {battery_pct}%", f"Dirt left: {len(grid.dirt)}", f"Mode: {robot.mode}"]
        for i, s in enumerate(stats):
            surf = small_font.render(s, True, (240, 240, 240))
            screen.blit(surf, (6, 6 + i * 18))

        pygame.display.flip()
        frames += 1
        clock.tick(FPS)

    # finishing screen
    if end_reason is None:
        end_reason = "Simulation ended."

    if won:
        draw_confetti_init(GRID_W * CELL_SIZE, GRID_H * CELL_SIZE)

    finish_start = time.time()
    while True:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                sys.exit()

        screen.fill((20, 20, 20))
        draw_grid(screen, grid, CELL_SIZE)
        if won:
            draw_confetti(screen)
        draw_text_center(screen, end_reason, size=44, color=(200, 255, 200) if won else (255, 120, 120))
        pygame.display.flip()

        if time.time() - finish_start >= END_SCREEN_SECONDS:
            break
        pygame.time.wait(50)

    pygame.quit()
    sys.exit()


if __name__ == '__main__':
    main()

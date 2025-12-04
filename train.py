"""
Train a Q-learning agent in headless mode and save it to q_agent.pkl.
"""
import pickle
from grid import Grid
from robot import Robot
from rl_agent import QLearningAgent

EPISODES = 200
MAX_STEPS = 400

def train():
    agent = QLearningAgent(actions=list(range(5)), alpha=0.5, gamma=0.9, eps=0.25)
    for ep in range(EPISODES):
        grid = Grid(12, 8, num_static_obstacles=12, num_moving_obstacles=2, num_dirt=6, dirt_respawn_prob=0.0, num_charging=2)
        robot = Robot(grid, battery_max=120, mode='ql', q_agent=agent)
        for step in range(MAX_STEPS):
            robot.act()
            if grid.robot_hits_obstacle(robot.pos):
                break
            if robot.battery <= 0:
                break
            if grid.is_goal_reached(robot.pos) and grid.cleaned_all_and_goal_enabled:
                break
        agent.eps = max(0.02, agent.eps * 0.995)
        if ep % 10 == 0:
            print(f"Episode {ep}/{EPISODES} - eps {agent.eps:.3f}")
    with open('q_agent.pkl', 'wb') as f:
        pickle.dump(agent, f)
    print("Training complete. q_agent.pkl saved.")

if __name__ == '__main__':
    train()

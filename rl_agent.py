"""
Small Q-learning scaffold.
"""
import random
from collections import defaultdict

class QLearningAgent:
    def __init__(self, actions, alpha=0.5, gamma=0.9, eps=0.1):
        self.q = defaultdict(float)
        self.alpha = alpha
        self.gamma = gamma
        self.eps = eps
        self.actions = actions

    def get_q(self, s, a):
        return self.q[(s,a)]

    def choose(self, s):
        if random.random() < self.eps:
            return random.choice(self.actions)
        vals = [(self.get_q(s,a), a) for a in self.actions]
        return max(vals)[1]

    def update(self, s, a, r, s2):
        best_next = max([self.get_q(s2, a2) for a2 in self.actions])
        cur = self.get_q(s,a)
        self.q[(s,a)] = cur + self.alpha*(r + self.gamma*best_next - cur)

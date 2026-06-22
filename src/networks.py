"""PyTorch neural network definitions for TD3."""

import torch
import torch.nn as nn
import torch.nn.functional as F


class Actor(nn.Module):
    """Actor network: maps state -> action."""

    def __init__(self, state_dim: int, action_dim: int):
        super().__init__()
        self.layer_1 = nn.Linear(state_dim, 800)
        self.layer_2 = nn.Linear(800, 600)
        self.layer_3 = nn.Linear(600, action_dim)
        self.tanh = nn.Tanh()

    def forward(self, state):
        state = F.relu(self.layer_1(state))
        state = F.relu(self.layer_2(state))
        return self.tanh(self.layer_3(state))


class Critic(nn.Module):
    def __init__(self, state_dim, action_dim):
        super(Critic, self).__init__()

        # Q1 state branch
        self.q1_state_fc = nn.Linear(state_dim, 800)
        self.q1_state_tl = nn.Linear(800, 600)

        # Q1 action branch
        self.q1_action_tl = nn.Linear(action_dim, 600)

        # Q1 after concatenation
        self.q1_fc = nn.Linear(1200, 600)
        self.q1_out = nn.Linear(600, 1)

        # Q2 state branch
        self.q2_state_fc = nn.Linear(state_dim, 800)
        self.q2_state_tl = nn.Linear(800, 600)

        # Q2 action branch
        self.q2_action_tl = nn.Linear(action_dim, 600)

        # Q2 after concatenation
        self.q2_fc = nn.Linear(1200, 600)
        self.q2_out = nn.Linear(600, 1)

    def forward(self, s, a):
        # Q1 network
        q1_s = F.relu(self.q1_state_fc(s))
        q1_s = F.relu(self.q1_state_tl(q1_s))

        q1_a = F.relu(self.q1_action_tl(a))

        q1 = torch.cat([q1_s, q1_a], dim=1)
        q1 = F.relu(self.q1_fc(q1))
        q1 = self.q1_out(q1)

        # Q2 network
        q2_s = F.relu(self.q2_state_fc(s))
        q2_s = F.relu(self.q2_state_tl(q2_s))

        q2_a = F.relu(self.q2_action_tl(a))

        q2 = torch.cat([q2_s, q2_a], dim=1)
        q2 = F.relu(self.q2_fc(q2))
        q2 = self.q2_out(q2)

        return q1, q2

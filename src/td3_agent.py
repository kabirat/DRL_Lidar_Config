"""TD3 agent implementation."""

import os

import torch
import torch.nn.functional as F
from numpy import inf
from torch.utils.tensorboard import SummaryWriter

from networks import Actor, Critic


class TD3:
    """Twin Delayed Deep Deterministic Policy Gradient agent."""

    def __init__(self, state_dim: int, action_dim: int, max_action: float, learning_rate: float, device):
        self.device = device
        self.max_action = max_action

        self.actor = Actor(state_dim, action_dim).to(device)
        self.actor_target = Actor(state_dim, action_dim).to(device)
        self.actor_target.load_state_dict(self.actor.state_dict())
        self.actor_optimizer = torch.optim.Adam(self.actor.parameters(), lr=learning_rate)

        
        self.critic = Critic(state_dim, action_dim).to(device)
        self.critic_target = Critic(state_dim, action_dim).to(device)
        self.critic_target.load_state_dict(self.critic.state_dict())
        self.critic_optimizer = torch.optim.Adam(self.critic.parameters(), lr=learning_rate)

        self.writer = SummaryWriter()
        self.iter_count = 0

    def get_action(self, state):
        """Return actor action for a single state."""
        state = torch.Tensor(state.reshape(1, -1)).to(self.device)
        return self.actor(state).cpu().data.numpy().flatten()

    def train(
        self,
        replay_buffer,
        iterations: int,
        batch_size: int = 100,
        discount: float = 1.0,
        tau: float = 0.005,
        policy_noise: float = 0.2,
        noise_clip: float = 0.5,
        policy_freq: int = 2,
    ):
        """Train actor and critic networks using replay-buffer samples."""
        av_q = 0.0
        max_q = -inf
        av_loss = 0.0

        for iteration in range(iterations):
            batch_states, batch_actions, batch_rewards, batch_dones, batch_next_states = (
                replay_buffer.sample_batch(batch_size)
            )

            state = torch.Tensor(batch_states).to(self.device)
            next_state = torch.Tensor(batch_next_states).to(self.device)
            action = torch.Tensor(batch_actions).to(self.device)
            reward = torch.Tensor(batch_rewards).to(self.device)
            done = torch.Tensor(batch_dones).to(self.device)

            next_action = self.actor_target(next_state)
            noise = torch.Tensor(batch_actions).data.normal_(0, policy_noise).to(
                self.device
            )
            noise = noise.clamp(-noise_clip, noise_clip)
            next_action = (next_action + noise).clamp(
                -self.max_action, self.max_action
            )

            target_q1, target_q2 = self.critic_target(next_state, next_action)
            target_q = torch.min(target_q1, target_q2)
            av_q += torch.mean(target_q)
            max_q = max(max_q, torch.max(target_q))
            target_q = reward + ((1 - done) * discount * target_q).detach()

            current_q1, current_q2 = self.critic(state, action)
            loss = F.mse_loss(current_q1, target_q) + F.mse_loss(
                current_q2, target_q
            )

            self.critic_optimizer.zero_grad()
            loss.backward()
            self.critic_optimizer.step()

            if iteration % policy_freq == 0:
                actor_loss, _ = self.critic(state, self.actor(state))
                actor_loss = -actor_loss.mean()
                self.actor_optimizer.zero_grad()
                actor_loss.backward()
                self.actor_optimizer.step()

                self._soft_update(self.actor, self.actor_target, tau)
                self._soft_update(self.critic, self.critic_target, tau)

            av_loss += loss

        self.iter_count += 1
        self.writer.add_scalar("loss", av_loss / iterations, self.iter_count)
        self.writer.add_scalar("Av. Q", av_q / iterations, self.iter_count)
        self.writer.add_scalar("Max. Q", max_q, self.iter_count)

    @staticmethod
    def _soft_update(source_network, target_network, tau: float):
        """Slowly update target network parameters."""
        for param, target_param in zip(
            source_network.parameters(), target_network.parameters()
        ):
            target_param.data.copy_(tau * param.data + (1 - tau) * target_param.data)

    def save(self, filename: str, directory: str):
        """Save actor and critic parameters."""
        os.makedirs(directory, exist_ok=True)
        torch.save(self.actor.state_dict(), f"{directory}/{filename}_actor.pth")
        torch.save(self.critic.state_dict(), f"{directory}/{filename}_critic.pth")

    def load(self, filename: str, directory: str):
        """Load actor and critic parameters."""
        self.actor.load_state_dict(torch.load(f"{directory}/{filename}_actor.pth"))
        self.critic.load_state_dict(torch.load(f"{directory}/{filename}_critic.pth"))

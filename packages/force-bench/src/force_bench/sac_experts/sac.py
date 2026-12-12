"""Soft actor-critic with independent Gaussian observation noise."""

import math
from copy import deepcopy

import torch
from torch import nn
from torch.nn import functional as F
from torch.distributions import Normal


def _mlp(input_dim, output_dim, hidden_dim):
    return nn.Sequential(
        nn.Linear(input_dim, hidden_dim), nn.ReLU(),
        nn.Linear(hidden_dim, hidden_dim), nn.ReLU(),
        nn.Linear(hidden_dim, output_dim),
    )


class PrivilegedSAC(nn.Module):
    """A tanh-Gaussian actor, twin soft Q-functions, and learned temperature."""

    def __init__(self, obs_dim, action_dim, noise_level=0.1, lr=3e-4, hidden_dim=256,
                 gamma=0.99, tau=0.005, device="cpu"):
        super().__init__()
        if not 0.0 <= noise_level <= 1.0:
            raise ValueError("noise_level must be in [0, 1]")
        self.noise_level = noise_level
        self.gamma = gamma
        self.tau = tau
        self.target_entropy = -float(action_dim)
        self.actor = _mlp(obs_dim, 2 * action_dim, hidden_dim)
        self.critics = nn.ModuleList([_mlp(obs_dim + action_dim, 1, hidden_dim) for _ in range(2)])
        self.targets = deepcopy(self.critics).requires_grad_(False)
        self.log_alpha = nn.Parameter(torch.tensor(math.log(0.2)))
        self.to(device)
        self.actor_optimizer = torch.optim.Adam(self.actor.parameters(), lr=lr)
        self.critic_optimizer = torch.optim.Adam(self.critics.parameters(), lr=lr)
        self.alpha_optimizer = torch.optim.Adam([self.log_alpha], lr=lr)
        self.config = dict(obs_dim=obs_dim, action_dim=action_dim, noise_level=noise_level,
                           lr=lr, hidden_dim=hidden_dim, gamma=gamma, tau=tau)

    def _tensor(self, value):
        return torch.as_tensor(value, dtype=torch.float32, device=self.log_alpha.device)

    def _make_obs(self, obs):
        if self.noise_level == 0.0:
            return obs
        return torch.lerp(obs, torch.randn_like(obs), self.noise_level)

    def _sample(self, obs):
        mean, log_std = self.actor(obs).chunk(2, dim=-1)
        dist = Normal(mean, log_std.clamp(-5.0, 2.0).exp())
        latent = dist.rsample()
        # Stable form of log(1 - tanh(latent)**2).
        log_jacobian = 2.0 * (math.log(2.0) - latent - F.softplus(-2.0 * latent))
        log_prob = (dist.log_prob(latent) - log_jacobian).sum(dim=-1, keepdim=True)
        return latent.tanh(), log_prob

    @torch.no_grad()
    def act(self, obs, *, deterministic=False):
        """Return a normalized action. Deterministic evaluation uses the clean observation."""
        obs = self._tensor(obs)
        if deterministic:
            mean, _ = self.actor(obs).chunk(2, dim=-1)
            return mean.tanh().cpu().numpy()
        action, _ = self._sample(self._make_obs(obs))
        return action.cpu().numpy()

    @staticmethod
    def _q_values(critics, obs, actions):
        inputs = torch.cat((obs, actions), dim=-1)
        return critics[0](inputs), critics[1](inputs)

    def update(self, obs, actions, rewards, next_obs, terminated):
        """Apply one SAC update to a batch of clean replay observations."""
        obs = self._make_obs(self._tensor(obs))
        next_obs = self._make_obs(self._tensor(next_obs))
        actions = self._tensor(actions)
        rewards = self._tensor(rewards).reshape(-1, 1)
        terminated = self._tensor(terminated).reshape(-1, 1)
        alpha = self.log_alpha.detach().exp()

        with torch.no_grad():
            next_actions, next_log_prob = self._sample(next_obs)
            next_q = torch.minimum(*self._q_values(self.targets, next_obs, next_actions))
            next_value = next_q - alpha * next_log_prob
            target = rewards + self.gamma * torch.where(terminated.bool(), 0.0, next_value)

        q1, q2 = self._q_values(self.critics, obs, actions)
        critic_loss = F.mse_loss(q1, target) + F.mse_loss(q2, target)
        self.critic_optimizer.zero_grad(set_to_none=True)
        critic_loss.backward()
        self.critic_optimizer.step()

        self.critics.requires_grad_(False)
        policy_actions, log_prob = self._sample(obs)
        policy_q = torch.minimum(*self._q_values(self.critics, obs, policy_actions))
        actor_loss = (alpha * log_prob - policy_q).mean()
        self.actor_optimizer.zero_grad(set_to_none=True)
        actor_loss.backward()
        self.actor_optimizer.step()
        self.critics.requires_grad_(True)

        alpha_loss = -(self.log_alpha * (log_prob.detach() + self.target_entropy)).mean()
        self.alpha_optimizer.zero_grad(set_to_none=True)
        alpha_loss.backward()
        self.alpha_optimizer.step()

        with torch.no_grad():
            for target_param, param in zip(self.targets.parameters(), self.critics.parameters()):
                target_param.lerp_(param, self.tau)

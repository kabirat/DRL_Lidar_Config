"""Evaluation helper for trained or training TD3 policy."""

import numpy as np


def evaluate(env, network, epoch: int, eval_episodes: int = 10):
    """Run deterministic evaluation episodes and return average reward."""
    avg_reward = 0.0
    collisions = 0

    for _ in range(eval_episodes):
        count = 0
        state = env.reset()
        done = False

        while not done and count < 501:
            action = network.get_action(np.array(state))
            env_action = [(action[0] + 1) / 2, action[1]]
            state, reward, done, _ = env.step(env_action)
            avg_reward += reward
            count += 1

            if reward < -90:
                collisions += 1

    avg_reward /= eval_episodes
    avg_collision = collisions / eval_episodes

    print("..............................................")
    print(
        "Average Reward over %i Evaluation Episodes, Epoch %i: %f, %f"
        % (eval_episodes, epoch, avg_reward, avg_collision)
    )
    print("..............................................")

    return avg_reward

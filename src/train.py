"""Main entry point for TD3 robot training."""

import os
import time

import numpy as np
import rospy
import torch

from config import LidarConfig, TrainingConfig
from env import GazeboEnv
from evaluation import evaluate
from relay_buffer import ReplayBuffer
from td3_agent import TD3


def choose_action(network, state, action_dim, max_action, exploration_noise):
    """Get policy action and add exploration noise."""
    action = network.get_action(np.array(state))
    action = (action + np.random.normal(0, exploration_noise, size=action_dim)).clip(
        -max_action, max_action
    )
    return action


def maybe_force_random_near_obstacle(
    state, action, random_near_obstacle, count_rand_actions, random_action
):
    """Force random reverse actions near obstacles to improve exploration."""
    if not random_near_obstacle:
        return action, count_rand_actions, random_action

    if np.random.uniform(0, 1) > 0.85 and min(state[4:-8]) < 0.6 and count_rand_actions < 1:
        count_rand_actions = np.random.randint(8, 15)
        random_action = np.random.uniform(-1, 1, 2)

    if count_rand_actions > 0:
        count_rand_actions -= 1
        action = random_action
        action[0] = -1

    return action, count_rand_actions, random_action


def main():
    config = TrainingConfig()
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")

    os.makedirs("./results", exist_ok=True)
    if config.save_model:
        os.makedirs("./runtime_models", exist_ok=True)

    rospy.init_node("gym", anonymous=True)

    env = GazeboEnv(
        environment_dim=config.environment_dim,
        lidar_config=LidarConfig(h_mm=103.0, L_mm=100.0),
    )
    time.sleep(5)

    torch.manual_seed(config.seed)
    np.random.seed(config.seed)

    state_dim = config.environment_dim + config.robot_dim
    network = TD3(state_dim, config.action_dim, config.max_action, config.learning_rate, device)
    replay_buffer = ReplayBuffer(config.buffer_size, config.seed)

    if config.load_model:
        try:
            network.load(config.file_name, "./runtime_models")
        except Exception:
            print("Could not load stored model parameters; starting from random weights")

    evaluations = []
    timestep = 0
    timesteps_since_eval = 0
    episode_num = 0
    done = True
    epoch = 1
    episode_timesteps = 0
    episode_reward = 0.0
    count_rand_actions = 0
    random_action = []
    exploration_noise = config.expl_noise

    while episode_num < config.max_episodes and not rospy.is_shutdown():
        if done:
            if timestep != 0:
                network.train(
                    replay_buffer,
                    episode_timesteps,
                    config.batch_size,
                    config.discount,
                    config.tau,
                    config.policy_noise,
                    config.noise_clip,
                    config.policy_freq,
                )

            if episode_num > 0 and episode_num % 10 == 0:
                print("Validating")
                timesteps_since_eval %= config.eval_freq
                evaluations.append(evaluate(env, network, epoch, config.eval_ep))
                network.save(config.file_name, directory="./runtime_models")
                np.save("./results/%s" % config.file_name, evaluations)
                epoch += 1

            state = env.reset()
            done = False
            episode_reward = 0.0
            episode_timesteps = 0
            episode_num += 1

        if exploration_noise > config.expl_min:
            exploration_noise -= (1 - config.expl_min) / config.expl_decay_steps

        action = choose_action(
            network,
            state,
            config.action_dim,
            config.max_action,
            exploration_noise,
        )
        action, count_rand_actions, random_action = maybe_force_random_near_obstacle(
            state,
            action,
            config.random_near_obstacle,
            count_rand_actions,
            random_action,
        )

        # Convert actor output to environment action:
        # linear velocity in [0, 1], angular velocity in [-1, 1].
        env_action = [(action[0] + 1) / 2, action[1]]
        next_state, reward, done, target = env.step(env_action)

        done_bool = 0 if episode_timesteps + 1 == config.max_ep else int(done)
        done = 1 if episode_timesteps + 1 == config.max_ep else int(done)
        episode_reward += reward

        replay_buffer.add(state, action, reward, done_bool, next_state)

        state = next_state
        episode_timesteps += 1
        timestep += 1
        timesteps_since_eval += 1

    evaluations.append(evaluate(env, network, epoch, config.eval_ep))
    if config.save_model:
        network.save(config.file_name, directory="./models")
    np.save("./results/%s" % config.file_name, evaluations)


if __name__ == "__main__":
    main()

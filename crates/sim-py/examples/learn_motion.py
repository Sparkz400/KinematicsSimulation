"""Learn a motion controller by trial and error in the environment `kinematics_sim/Motion-v0`, with NumPy alone: a linear policy
in torque mode, found by the cross-entropy method (try policies around the best so far, keep the best tenth, repeat).

    pip install "kinematics-sim[gym]"
    python crates/sim-py/examples/learn_motion.py [MACHINE]

Any library that takes a Gymnasium environment (Stable-Baselines3, CleanRL, ...) can take its place.
"""

import sys

import gymnasium
import numpy as np

import kinematics_sim as ks
import kinematics_sim.gym  # noqa: F401  registers the environment


def episode(env, policy: np.ndarray, seed: int) -> float:
    """The mean reward per step of the whole time, 1 at best: what an episode ended early has not had counts as 0."""
    obs, _ = env.reset(seed=seed)
    total, over = 0.0, False
    while not over:
        obs, reward, terminated, truncated, _ = env.step(policy @ obs)
        total, over = total + reward, terminated or truncated
    return total / env.unwrapped.steps


def main(machine: str, rounds: int = 6, tries: int = 30, seed: int = 0) -> tuple[float, float]:
    env = gymnasium.make("kinematics_sim/Motion-v0", config=machine, time=0.3)
    random = np.random.default_rng(seed)
    shape = (env.action_space.shape[0], env.observation_space.shape[0])
    mean, spread = np.zeros(shape), np.full(shape, 1.0)

    def score(policy: np.ndarray, first: int, count: int) -> float:
        return float(np.mean([episode(env, policy, first + k) for k in range(count)]))

    unseen = 1_000_000  # the seeds of the test: targets and machines no round has
    before = score(mean, unseen, 10)
    print(f"standing still: {before:.3f}")
    for k in range(rounds):
        policies = mean + spread * random.standard_normal((tries, *shape))
        scores = np.array([score(p, 1000 * k, 4) for p in policies])
        best = policies[np.argsort(scores)[-max(3, tries // 10) :]]
        mean, spread = best.mean(0), best.std(0) + 0.05
        print(f"round {k + 1}: best {scores.max():.3f}, median {np.median(scores):.3f}")
    after = score(mean, unseen, 10)
    print(f"learned, on machines and targets not seen: {after:.3f}")
    return before, after


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else ks.machines()[0]["id"])

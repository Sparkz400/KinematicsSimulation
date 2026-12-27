"""What learns from the simulation: the Gymnasium environment (`kinematics_sim.gym`), the drives' readings and drawn machines it
is made of, and the labelled fault recordings. The tests name no machine: they take the first of the registry with one motor."""

import csv
import importlib.util
from pathlib import Path

import numpy as np
import pytest

import kinematics_sim as ks

gymnasium = pytest.importorskip("gymnasium")
from gymnasium.utils.env_checker import check_env  # noqa: E402

import kinematics_sim.gym  # noqa: E402

EXAMPLES = Path(__file__).resolve().parents[1] / "examples"


def example(name: str):
    spec = importlib.util.spec_from_file_location(name, EXAMPLES / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


MACHINE = example("own_controller").one_motor_machine()


def make(**options):
    return gymnasium.make("kinematics_sim/Motion-v0", config=MACHINE, time=0.3, **options)


def test_gymnasium_accepts_the_environment():
    for action in ("torque", "velocity"):
        check_env(make(action=action).unwrapped)


def test_a_seed_gives_the_episode_again():
    def episode(seed):
        env, rows = make(), []
        obs, info = env.reset(seed=seed)
        env.action_space.seed(3)
        for _ in range(40):
            rows.append(np.append(obs, info["target"]))
            obs, reward, *_ = env.step(env.action_space.sample())
            rows[-1] = np.append(rows[-1], reward)
        return np.array(rows)

    first = episode(5)
    assert np.array_equal(first, episode(5))
    assert not np.array_equal(first, episode(6))


def total(env, policy, seed=1):
    obs, _ = env.reset(seed=seed)
    steps, whole, over = 0, 0.0, False
    while not over:
        obs, reward, terminated, truncated, _ = env.step(policy(obs))
        steps, whole, over = steps + 1, whole + reward, terminated or truncated
    return whole / env.unwrapped.steps, steps


def test_following_the_setpoint_pays_and_standing_still_does_not():
    """In velocity mode the setpoint's speed plus a tenth of the angle to go a cycle is a position loop with feedforward by hand: it
    keeps within a scale all along, so it gets nearly the whole reward."""
    env = make(action="velocity", reach=1.0)
    n = env.action_space.shape[0]
    follow, _ = total(env, lambda o: np.clip(o[2 * n : 3 * n] + 0.5 * o[:n], -1, 1))
    still, _ = total(env, lambda o: np.zeros(n))
    assert follow > 0.9
    assert still < follow - 0.2


def test_a_lost_motor_ends_the_episode():
    env = make(lost=2.0)
    n = env.action_space.shape[0]
    _, steps = total(env, lambda o: np.ones(n))
    assert steps < env.unwrapped.steps


def test_a_drive_that_trips_ends_the_episode():
    """Braking from full speed with next to no braking resistor drives the DC link up until the drive switches off; another step on
    it would raise."""
    config = ks.Config(MACHINE)
    config.set("ratings.braking_resistor_peak_w = 1.0\nratings.braking_resistor_continuous_w = 1.0")
    env = gymnasium.make("kinematics_sim/Motion-v0", config=config, time=0.3, lost=1e9)
    n = env.action_space.shape[0]
    k = [0]

    def there_and_back(_):
        k[0] += 1
        return np.full(n, 1.0 if k[0] < 10 else -1.0)

    _, steps = total(env, there_and_back)
    assert steps < env.unwrapped.steps and not env.unwrapped.sim.enabled


def test_an_episode_takes_the_target_it_is_given():
    env = make(vary=False)
    axes = env.unwrapped.sim.axes
    target = [0.6 * low + 0.4 * high for low, high in zip(axes["min"], axes["max"])]
    _, info = env.reset(options={"target": target})
    assert info["target"] == pytest.approx(target)
    with pytest.raises(ValueError):
        env.reset(options={"target": [1e6 for _ in target]})


def test_a_fault_changes_the_machine_and_not_the_plan():
    cfg = ks.Config(MACHINE)
    healthy = gymnasium.make("kinematics_sim/Motion-v0", config=cfg, time=0.3, vary=False)
    cfg["fault"] = [{"part": f"motor.{ks.Sim(cfg).motors['id'][0]}", "kind": "magnet_loss"}]
    weak = gymnasium.make("kinematics_sim/Motion-v0", config=cfg, time=0.3, vary=False)
    a, b = healthy.reset(seed=2), weak.reset(seed=2)
    assert np.array_equal(healthy.unwrapped.setpoints, weak.unwrapped.setpoints)
    assert np.array_equal(a[1]["target"], b[1]["target"])
    push = np.full(healthy.action_space.shape, 0.3, np.float32)
    ends = [[env.step(push)[4]["error"][0] for _ in range(5)][-1] for env in (healthy, weak)]
    assert ends[0] != ends[1]


def test_a_drawn_machine_is_within_its_bounds():
    cfg = ks.Config(MACHINE)
    one, again, other = cfg.drawn(1), cfg.drawn(1), cfg.drawn(2)
    assert one.to_toml() == again.to_toml() != other.to_toml()
    moved = 0
    for path, was in cfg.leaves().items():
        try:
            low, high = cfg[f"bounds.{path}"]
        except KeyError:
            continue
        assert was == one[path] or low <= one[path] <= high, path
        moved += was != one[path]
    assert moved > 3


def test_the_readings_have_the_sensors_errors():
    cfg = ks.Config(MACHINE)
    sim = ks.Sim(cfg)
    motor = f"motor.{sim.motors['id'][0]}"
    cfg["fault"] = [{"part": motor, "kind": "encoder_noise"}]
    sim = ks.Sim(cfg)
    off = []
    for _ in range(400):
        sim.step(time=0.001)
        off.append(sim.readings()[f"{motor}.angle"] - sim.signals()[f"{motor}.angle"])
    # 1 mrad at severity 1 (faults.toml, encoder_noise_at_full_rad).
    assert np.std(off) == pytest.approx(1e-3, rel=0.15)


def test_a_dataset_is_labelled_and_a_detector_learns_from_it(tmp_path):
    found = example("fault_detection").main(MACHINE, tmp_path / "faults", draws=6)
    with open(tmp_path / "faults" / "runs.csv", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == found["runs"] and {r["draw"] for r in rows} == {str(d) for d in range(6)}
    # Machines it has not seen, far better than a guess among the classes.
    assert found["right"] > 0.6 and found["classes"] >= 4
    with pytest.raises(ValueError):
        ks.fault_dataset(ks.Config(MACHINE), tmp_path / "faults")


def test_a_policy_learns():
    """The example's search ends well above the policy it starts from, on machines and targets it has not seen."""
    before, after = example("learn_motion").main(MACHINE, rounds=3)
    assert after > before + 0.1

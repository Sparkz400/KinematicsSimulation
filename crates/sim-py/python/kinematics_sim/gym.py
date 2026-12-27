"""A learning environment on the simulated machine, for Gymnasium (pip install "kinematics-sim[gym]"): a policy moves the motors
through their drives' torque or velocity mode and is rewarded for following a planned move. See docs/python.md, "Learn a controller".

    import gymnasium
    import kinematics_sim.gym
    env = gymnasium.make("kinematics_sim/Motion-v0", config=ks.machines()[0])
"""

from __future__ import annotations

from typing import Any

import gymnasium
import numpy as np

import kinematics_sim as ks

__all__ = ["MotionEnv"]


class MotionEnv(gymnasium.Env):
    """Follow the machine's own planned move from its start pose to a random target.

    Every episode draws a target pose within `reach` (a share of each axis's range around the start pose, cut at its ends) and plans
    the move there with the config's own limits, as `ks.run(move_to=...)` does. With `vary` the machine itself is drawn
    from the config's `[bounds]` too (`Config.drawn`), while the plan stays that of the config: the policy meets the
    uncertainty the real machine has. A fault in the config acts as in every other run.

    Action, per motor in [-1, 1]: the share of the motor's peak torque (`action="torque"`) or highest speed (`"velocity"`).
    Observation, per motor: the angle still to go to the setpoint over `scale` (what the motor turns in 10 ms at its highest speed);
    its speed; the setpoint's speed now and one step on; the last action; speeds as shares of the highest. Angle and speed are the
    drives' readings (`Sim.readings`), not the true ones.
    Reward, per step in (-`effort`, 1]: the mean over the motors of exp(-(angle to go / scale)^2), less `effort` times
    the mean square of the action. It never pays to end early: a step on the move gives more than none.
    Terminated where the drives switch off (a trip: DC link overvoltage, or their monitoring) or a motor is more than `lost` scales off; truncated
    after `time` seconds.
    """

    metadata = {"render_modes": []}

    def __init__(
        self,
        config: ks.Config | str,
        *,
        action: str = "torque",
        time: float = 1.0,
        cycle: float | None = None,
        reach: float = 0.2,
        vary: bool = True,
        effort: float = 0.05,
        lost: float = 20.0,
    ) -> None:
        if action not in ("torque", "velocity"):
            raise ValueError(f'action = {action!r}: "torque" or "velocity"')
        if not 0.0 < reach <= 1.0:
            raise ValueError(f"reach = {reach}: above 0 and at most 1")
        self.config = ks.Config(config) if isinstance(config, str) else config.copy()
        self.sim = ks.Sim(self.config)
        # The controller plans the healthy machine: a faulty one's run may trip on the way.
        self._planned = self.config.copy()
        try:
            self._planned["fault"] = []
        except KeyError:  # a config without the key has no faults
            pass
        self.action, self.reach, self.vary, self.effort, self.lost = action, reach, vary, effort, lost
        # Whole base steps, so that the plan's samples are the episode's.
        self._every = max(1, round((cycle or self.sim.cycle) / self.sim.dt))
        self.cycle = self._every * self.sim.dt
        self.steps = round(time / self.cycle)
        if self.steps < 1:
            raise ValueError(f"time = {time}: at least one cycle of {self.cycle} s")
        motors, axes = self.sim.motors, self.sim.axes
        self._ids = motors["id"]
        self._torque, self._speed = np.array(motors["torque"]), np.array(motors["speed"])
        self._scale = 0.01 * self._speed
        self._low, self._high = np.array(axes["min"]), np.array(axes["max"])
        start = self.sim.signals()
        self._start = np.array([start[f"axis.{a}.position"] for a in axes["id"]])
        n = len(self._ids)
        self.action_space = gymnasium.spaces.Box(-1.0, 1.0, (n,), np.float32)
        self.observation_space = gymnasium.spaces.Box(-np.inf, np.inf, (5 * n,), np.float32)

    def _plan(self, target: np.ndarray) -> np.ndarray:
        """The motors' angle setpoints of the move to `target`, a row per step and one more."""
        time = (self.steps + 1) * self.cycle
        run = ks.run(self._planned, move_to=target.tolist(), time=time, every=self._every)
        return np.column_stack([run[f"motor.{m}.angle_setpoint"] for m in self._ids])

    def reset(self, *, seed: int | None = None, options: dict[str, Any] | None = None):
        """`options={"target": [...]}` gives the target pose, a value per tool axis, instead of a random one."""
        super().reset(seed=seed)
        target = (options or {}).get("target")
        if target is not None:
            self.target = np.asarray(target, dtype=float)
            self.setpoints = self._plan(self.target)
        else:
            span = self.reach * (self._high - self._low)
            for tries in range(100):
                self.target = self.np_random.uniform(
                    np.maximum(self._low, self._start - span), np.minimum(self._high, self._start + span)
                )
                try:
                    self.setpoints = self._plan(self.target)
                    break
                except ValueError:  # a pose the machine cannot reach: another one
                    if tries == 99:
                        raise
        machine = self.config.drawn(int(self.np_random.integers(2**32))) if self.vary else self.config
        self.sim = ks.Sim(machine)
        self._step, self._last = 0, np.zeros(len(self._ids))
        return self._observe(), self._info()

    def _observe(self) -> np.ndarray:
        read = self.sim.readings()
        angle = np.array([read[f"motor.{m}.angle"] for m in self._ids])
        speed = np.array([read[f"motor.{m}.speed"] for m in self._ids])
        at, last = self._step, len(self.setpoints) - 1
        rows = [self.setpoints[min(at + k, last)] for k in range(3)]
        rates = [(b - a) / self.cycle for a, b in zip(rows, rows[1:])]
        self._off = (rows[0] - angle) / self._scale
        parts = [self._off, speed / self._speed, *(r / self._speed for r in rates), self._last]
        return np.concatenate(parts).astype(np.float32)

    def _info(self) -> dict[str, Any]:
        """The time, the target pose and per motor the angle still to go to the setpoint, in the motor's unit."""
        return {"time": self.sim.time, "target": self.target.copy(), "error": self._off * self._scale}

    def step(self, action):
        action = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
        if self.action == "torque":
            self.sim.step(torque=(action * self._torque).tolist(), time=self.cycle)
        else:
            self.sim.step(velocity=(action * self._speed).tolist(), time=self.cycle)
        self._step, self._last = self._step + 1, action
        seen = self._observe()
        close = float(np.mean(np.exp(-np.square(self._off))))
        reward = close - self.effort * float(np.mean(np.square(action)))
        terminated = bool(not self.sim.enabled or np.any(~(np.abs(self._off) <= self.lost)))
        return seen, reward, terminated, self._step >= self.steps, self._info()


gymnasium.register("kinematics_sim/Motion-v0", entry_point="kinematics_sim.gym:MotionEnv")

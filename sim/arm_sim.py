"""Thin Python wrapper around the MuJoCo model in arm.xml.

Angles are in degrees and lengths in millimetres, the same units as the CAD
and the notebook. Joint angles follow the notebook convention: q1 is the
shoulder angle from horizontal, q2 is the elbow angle relative to link 1,
both counter-clockwise positive.

The interface (`set_targets`, `step`, `angles`) is meant to be swappable for a
real-hardware version that talks to the STS3215 servos, so code written
against the sim can later drive the arm.
"""

from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np

XML = Path(__file__).with_name("arm.xml")
L1 = 100.0  # mm, shoulder axis to elbow axis
L2 = 100.0  # mm, elbow axis to tool point
SERVO_TORQUE_LIMIT = 1.8  # N·m, matches forcerange in arm.xml
SERVO_MAX_SPEED = 260.0  # deg/s, ~STS3215 no-load speed at 7.4 V (estimate)


def fk(q1: float, q2: float) -> np.ndarray:
    """Tool point (x, y) in mm relative to the shoulder axis."""
    a, b = np.radians(q1), np.radians(q1 + q2)
    return np.array([L1 * np.cos(a) + L2 * np.cos(b), L1 * np.sin(a) + L2 * np.sin(b)])


def ik(x: float, y: float, elbow_up: bool = True) -> tuple[float, float]:
    """Joint angles (deg) that put the tool point at (x, y) mm. Raises if unreachable."""
    c2 = (x * x + y * y - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if abs(c2) > 1:
        raise ValueError(f"({x:.1f}, {y:.1f}) is out of reach")
    q2 = np.arccos(c2) * (-1 if elbow_up else 1)
    q1 = np.arctan2(y, x) - np.arctan2(L2 * np.sin(q2), L1 + L2 * np.cos(q2))
    return float(np.degrees(q1)), float(np.degrees(q2))


class ArmSim:
    def __init__(self, payload_kg: float = 0.1, max_speed: float = SERVO_MAX_SPEED):
        self.model = mujoco.MjModel.from_xml_path(str(XML))
        self.data = mujoco.MjData(self.model)
        self.max_speed = max_speed
        self._payload_body = self.model.body("payload").id
        self._payload_inertia = self.model.body_inertia[self._payload_body] / self.model.body_mass[self._payload_body]
        self.set_payload(payload_kg)
        self._target = np.zeros(2)  # deg, where the user wants the joints
        self._command = np.zeros(2)  # deg, speed-limited setpoint sent to the servos
        self._renderer = None
        self.reset(0, 0)

    # --- setup -------------------------------------------------------------
    def set_payload(self, kg: float) -> None:
        """Mass hanging at the tool point. 0 for an empty arm."""
        self.model.body_mass[self._payload_body] = kg
        self.model.body_inertia[self._payload_body] = self._payload_inertia * kg

    def reset(self, q1: float, q2: float) -> None:
        """Teleport to a pose at rest, with the servos holding it."""
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:] = np.radians([q1, q2])
        self._target[:] = self._command[:] = (q1, q2)
        self.data.ctrl[:] = np.radians(self._command)
        mujoco.mj_forward(self.model, self.data)

    # --- the hardware-like interface ---------------------------------------
    def set_targets(self, q1: float, q2: float) -> None:
        """Ask the servos to go to (q1, q2) deg. They move there at most at max_speed."""
        self._target[:] = (q1, q2)

    def step(self, seconds: float = 0.001) -> None:
        dt = self.model.opt.timestep
        for _ in range(max(1, round(seconds / dt))):
            # Servo-style motion profile: slew the setpoint toward the target at max speed.
            self._command += np.clip(self._target - self._command, -self.max_speed * dt, self.max_speed * dt)
            self.data.ctrl[:] = np.radians(self._command)
            mujoco.mj_step(self.model, self.data)

    def angles(self) -> np.ndarray:
        """Measured joint angles (deg), like reading the servo encoders."""
        return np.degrees(self.data.qpos[:2]).copy()

    def torques(self) -> np.ndarray:
        """Torque each servo is producing (N·m)."""
        return self.data.sensor("shoulder_torque").data[0], self.data.sensor("elbow_torque").data[0]

    def tool_xy(self) -> np.ndarray:
        """Simulated tool point (x, y) in mm relative to the shoulder axis, from the physics."""
        p = self.data.site("tool").xpos  # world, metres, Z-up
        shoulder = self.data.body("link1").xpos
        return np.array([p[0] - shoulder[0], p[2] - shoulder[2]]) * 1000

    # --- helpers -----------------------------------------------------------
    def run(self, trajectory, rate_hz: float = 50.0, settle: float = 0.5) -> dict:
        """Send a list of (q1, q2) targets at rate_hz, then settle. Returns a log of arrays."""
        log = {k: [] for k in ("t", "target", "q", "torque", "tool")}
        period = 1.0 / rate_hz
        steps = list(trajectory) + [trajectory[-1]] * int(settle * rate_hz)
        for q in steps:
            self.set_targets(*q)
            self.step(period)
            log["t"].append(self.data.time)
            log["target"].append(tuple(q))
            log["q"].append(self.angles())
            log["torque"].append(self.torques())
            log["tool"].append(self.tool_xy())
        return {k: np.array(v) for k, v in log.items()}

    def hold_torque(self, q1: float, q2: float, settle: float = 1.0) -> np.ndarray:
        """Steady-state servo torques (N·m) needed to hold a pose."""
        self.reset(q1, q2)
        self.step(settle)
        return np.array(self.torques())

    def snapshot(self, path: str | Path | None = None, camera: str = "front", size=(960, 720)) -> np.ndarray:
        """Render the current state to an RGB array (and a PNG if path is given)."""
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.model, height=size[1], width=size[0])
        self._renderer.update_scene(self.data, camera=camera)
        img = self._renderer.render()
        if path is not None:
            import matplotlib.pyplot as plt

            plt.imsave(path, img)
        return img


def move(q_from, q_to, seconds: float, rate_hz: float = 50.0):
    """Joint-space move with a smooth (cosine) velocity profile."""
    s = (1 - np.cos(np.linspace(0, np.pi, max(2, int(seconds * rate_hz))))) / 2
    return [tuple(np.asarray(q_from) + (np.asarray(q_to) - np.asarray(q_from)) * si) for si in s]


def line(p_from, p_to, seconds: float, rate_hz: float = 50.0, elbow_up: bool = True):
    """Straight-line tool move in mm, solved with IK at every sample."""
    s = (1 - np.cos(np.linspace(0, np.pi, max(2, int(seconds * rate_hz))))) / 2
    pts = np.asarray(p_from) + np.outer(s, np.asarray(p_to) - np.asarray(p_from))
    return [ik(x, y, elbow_up) for x, y in pts]

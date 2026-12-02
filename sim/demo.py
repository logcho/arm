"""Run the arm through a few moves and plot what the servos have to do.

    .venv/bin/python sim/demo.py          # writes sim/demo.png and sim/snapshot.png
    .venv/bin/python -m mujoco.viewer --mjcf="$PWD/sim/arm.xml"   # interactive viewer
"""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from arm_sim import SERVO_TORQUE_LIMIT, ArmSim, fk, ik, line, move

HERE = Path(__file__).parent


def main() -> None:
    sim = ArmSim(payload_kg=0.1)

    # 1. Worst static case: arm straight out horizontally.
    tau = sim.hold_torque(0, 0)
    print(f"Holding horizontal with 100 g payload: shoulder {tau[0]:+.3f} N·m, elbow {tau[1]:+.3f} N·m "
          f"(limit {SERVO_TORQUE_LIMIT} N·m -> {abs(tau[0]) / SERVO_TORQUE_LIMIT:.0%} of the shoulder servo)")

    # 2. A routine: joint moves, then a straight-line tool move solved with IK.
    sim.reset(90, 0)
    p0, p1 = (150.0, 60.0), (60.0, 150.0)
    q_line0 = ik(*p0)
    traj = (
        move((90, 0), (0, 0), 1.0)           # swing down to horizontal
        + move((0, 0), (45, 90), 1.0)        # bend the elbow
        + move((45, 90), q_line0, 1.0)       # go to the start of the line
        + line(p0, p1, 1.5)                  # straight line in task space
        + move(ik(*p1), (90, 0), 1.0)        # back to straight up
    )
    log = sim.run(traj)

    peak = np.abs(log["torque"]).max(axis=0)
    err = np.abs(log["q"] - log["target"]).max(axis=0)
    print(f"Routine: peak torque shoulder {peak[0]:.3f} N·m, elbow {peak[1]:.3f} N·m; "
          f"max tracking error shoulder {err[0]:.2f}°, elbow {err[1]:.2f}°")

    # Plot
    t = log["t"]
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))
    for i, name in enumerate(("shoulder", "elbow")):
        ax[0].plot(t, log["target"][:, i], "--", lw=1, label=f"{name} target")
        ax[0].plot(t, log["q"][:, i], lw=1.5, label=f"{name} actual")
        ax[1].plot(t, log["torque"][:, i], label=name)
    ax[0].set(title="Joint angles", xlabel="time (s)", ylabel="deg")
    ax[0].legend(fontsize=8)
    for s in (1, -1):
        ax[1].axhline(s * SERVO_TORQUE_LIMIT, color="r", ls=":", lw=1)
    ax[1].set(title="Servo torque (red: limit)", xlabel="time (s)", ylabel="N·m")
    ax[1].legend(fontsize=8)
    planned = np.array([fk(*q) for q in log["target"]])
    ax[2].plot(planned[:, 0], planned[:, 1], "--", lw=1, label="planned (FK of targets)")
    ax[2].plot(log["tool"][:, 0], log["tool"][:, 1], lw=1.5, label="simulated")
    ax[2].plot(0, 0, "ko")
    ax[2].set(title="Tool path (mm from shoulder)", xlabel="x", ylabel="y", aspect="equal")
    ax[2].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(HERE / "demo.png", dpi=110)

    sim.reset(45, 60)
    sim.snapshot(HERE / "snapshot.png")
    print("Wrote sim/demo.png and sim/snapshot.png")


if __name__ == "__main__":
    main()

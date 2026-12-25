"""Executa a simulação (headless ou viewer) e coleta métricas.

Exemplos (a partir de quadruped/):
  python -m sim.run --vx 0.15 --duration 10
  python -m sim.run --vx 0.15 --duration 10 --obstacles
  python -m sim.run --vx 0.15 --viewer          # janela interativa MuJoCo
"""
import argparse
import math
import os
import numpy as np
import mujoco
from .config import LEGS, STANCE_HEIGHT, TORQUE_RATED, TORQUE_STALL
from .controller import TrotController
from .kinematics import ik
from .config import HIP_Y, FOOT_Y

HERE = os.path.dirname(os.path.abspath(__file__))


def load_model(obstacles=False):
    name = "quadruped_obstacles.xml" if obstacles else "quadruped.xml"
    path = os.path.join(HERE, name)
    if not os.path.exists(path):
        from .build_model import main as build
        build()
    return mujoco.MjModel.from_xml_path(path)


def initial_state(model, data):
    data.qpos[:] = 0
    data.qpos[2] = STANCE_HEIGHT + 0.012  # pé é esfera r=12 mm
    data.qpos[3] = 1.0                    # quat identidade (w,x,y,z)
    for name, side, _ in LEGS:
        q = ik(side, (0.0, side * (FOOT_Y - HIP_Y), -STANCE_HEIGHT))
        for i, j in enumerate(("roll", "pitch", "knee")):
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{name}_{j}")
            data.qpos[model.jnt_qposadr[jid]] = q[i]
    mujoco.mj_forward(model, data)


def simulate(vx=0.15, vy=0.0, wz=0.0, duration=10.0, obstacles=False,
             freq=2.2, step_height=0.025, kp=18.0, kd=0.22, duty=0.70, record=False, **ctrl_kw):
    model = load_model(obstacles)
    data = mujoco.MjData(model)
    initial_state(model, data)
    ctrl = TrotController(model, freq=freq, step_height=step_height, kp=kp, kd=kd, duty=duty, **ctrl_kw)
    dt = model.opt.timestep
    steps = int(duration / dt)
    log = {k: [] for k in ("t", "x", "y", "z", "roll", "pitch", "tau")}
    fell_at = None
    for k in range(steps):
        t = k * dt
        ramp = min(1.0, max(0.0, (t - 0.7) / 1.0))  # 0,7 s parado, rampa de 1 s
        cmd = (vx * ramp, vy * ramp, wz * ramp)
        ctrl.apply(model, data, max(0.0, t - 0.7), cmd)
        mujoco.mj_step(model, data)
        if k % 10 == 0:
            w, x, y, z = data.qpos[3:7]
            roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
            pitch = math.asin(max(-1, min(1, 2 * (w * y - z * x))))
            log["t"].append(t); log["x"].append(data.qpos[0])
            log["y"].append(data.qpos[1]); log["z"].append(data.qpos[2])
            log["roll"].append(roll); log["pitch"].append(pitch)
            log["tau"].append(np.abs(data.ctrl).copy())
            if fell_at is None and (data.qpos[2] < 0.09 or abs(roll) > 1.0 or abs(pitch) > 1.0):
                fell_at = t
    for k in log:
        log[k] = np.array(log[k])
    tau = log["tau"] if len(log["tau"]) else np.zeros((1, 12))
    metrics = {
        "duration_s": duration,
        "distance_x_m": float(log["x"][-1] - log["x"][0]),
        "distance_y_m": float(log["y"][-1] - log["y"][0]),
        "mean_speed_m_s": float((log["x"][-1] - log["x"][0]) / duration),
        "final_height_m": float(log["z"][-1]),
        "min_height_m": float(log["z"].min()),
        "roll_rms_deg": float(np.degrees(np.sqrt(np.mean(log["roll"] ** 2)))),
        "pitch_rms_deg": float(np.degrees(np.sqrt(np.mean(log["pitch"] ** 2)))),
        "roll_max_deg": float(np.degrees(np.abs(log["roll"]).max())),
        "pitch_max_deg": float(np.degrees(np.abs(log["pitch"]).max())),
        "tau_peak_nm": float(tau.max()),
        "tau_peak_over_rated": float(tau.max() / TORQUE_RATED),
        "tau_peak_over_stall": float(tau.max() / TORQUE_STALL),
        "tau_p95_nm": float(np.percentile(tau, 95)),
        "frac_time_above_rated": float(np.mean(tau > TORQUE_RATED)),
        "fell_at_s": fell_at,
    }
    # torque de pico por tipo de junta (ordem dos atuadores: FL,FR,RL,RR x roll,pitch,knee)
    for i, j in enumerate(("roll", "pitch", "knee")):
        metrics[f"tau_peak_{j}_nm"] = float(tau[:, i::3].max())
    if record:
        return metrics, log, model, data
    return metrics


def main():
    ap = argparse.ArgumentParser(description="Quadrúpede Perfect Leg — simulação MuJoCo")
    ap.add_argument("--vx", type=float, default=0.15)
    ap.add_argument("--vy", type=float, default=0.0)
    ap.add_argument("--wz", type=float, default=0.0, help="yaw rate [rad/s]")
    ap.add_argument("--duration", type=float, default=10.0)
    ap.add_argument("--obstacles", action="store_true")
    ap.add_argument("--viewer", action="store_true")
    args = ap.parse_args()

    if args.viewer:
        import mujoco.viewer
        model = load_model(args.obstacles)
        data = mujoco.MjData(model)
        initial_state(model, data)
        ctrl = TrotController(model)
        with mujoco.viewer.launch_passive(model, data) as viewer:
            t = 0.0
            while viewer.is_running():
                ramp = min(1.0, max(0.0, (t - 0.7) / 1.0))
                ctrl.apply(model, data, max(0.0, t - 0.7), (args.vx * ramp, args.vy * ramp, args.wz * ramp))
                mujoco.mj_step(model, data)
                viewer.sync()
                t += model.opt.timestep
        return

    m = simulate(args.vx, args.vy, args.wz, args.duration, args.obstacles)
    for k, v in m.items():
        print(f"{k}: {v}")


if __name__ == "__main__":
    main()

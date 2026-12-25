"""Validação headless: ficar de pé, trotar no plano e cenário de obstáculos.

Gera sim/results/validacao.json, gráficos PNG e frames offscreen (se o
renderizador estiver disponível). Critério de aprovação do trote no plano:
distância >= 0,8 m em 10 s sem cair (altura final > 0,12 m).
Uso: python -m sim.validate
"""
import json
import os
import numpy as np
from .run import simulate
from .config import TORQUE_RATED, TORQUE_STALL

HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS = os.path.join(HERE, "results")


def plots(log, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 2, figsize=(11, 7))
    axes[0, 0].plot(log["t"], log["x"], label="x")
    axes[0, 0].plot(log["t"], log["y"], label="y")
    axes[0, 0].set_xlabel("t [s]"); axes[0, 0].set_ylabel("posição [m]")
    axes[0, 0].legend(); axes[0, 0].set_title("Trajetória do corpo")
    axes[0, 1].plot(log["t"], log["z"])
    axes[0, 1].set_xlabel("t [s]"); axes[0, 1].set_ylabel("altura [m]")
    axes[0, 1].set_title("Altura do corpo")
    axes[1, 0].plot(log["t"], np.degrees(log["roll"]), label="roll")
    axes[1, 0].plot(log["t"], np.degrees(log["pitch"]), label="pitch")
    axes[1, 0].set_xlabel("t [s]"); axes[1, 0].set_ylabel("graus")
    axes[1, 0].legend(); axes[1, 0].set_title("Atitude")
    tau = log["tau"]
    for i, nome in enumerate(("roll", "pitch", "knee")):
        axes[1, 1].plot(log["t"], tau[:, i::3].max(axis=1), label=nome)
    axes[1, 1].axhline(TORQUE_RATED, color="orange", ls="--", label="nominal")
    axes[1, 1].axhline(TORQUE_STALL, color="red", ls="--", label="stall")
    axes[1, 1].set_xlabel("t [s]"); axes[1, 1].set_ylabel("torque [N·m]")
    axes[1, 1].legend(fontsize=8); axes[1, 1].set_title("Torque de pico por junta")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def frames(path_prefix):
    """Frames offscreen do trote; retorna lista de arquivos ou [] se indisponível."""
    try:
        import mujoco
        from .run import load_model, initial_state
        from .controller import TrotController
        model = load_model(False)
        data = mujoco.MjData(model)
        initial_state(model, data)
        ctrl = TrotController(model)
        renderer = mujoco.Renderer(model, height=480, width=640)
        out = []
        targets = {1.0, 3.0, 5.0, 7.0}
        t = 0.0
        while t < 7.5:
            ramp = min(1.0, max(0.0, (t - 0.7) / 1.0))
            ctrl.apply(model, data, max(0.0, t - 0.7), (0.12 * ramp, 0, 0))
            mujoco.mj_step(model, data)
            t += model.opt.timestep
            hit = [x for x in targets if abs(t - x) < model.opt.timestep]
            if hit:
                targets.discard(hit[0])
                cam = mujoco.MjvCamera()
                cam.lookat[:] = [data.qpos[0], 0, 0.12]
                cam.distance, cam.azimuth, cam.elevation = 0.85, 135, -18
                renderer.update_scene(data, camera=cam)
                img = renderer.render()
                from PIL import Image
                fn = f"{path_prefix}_{hit[0]:.0f}s.png"
                Image.fromarray(img).save(fn)
                out.append(fn)
        return out
    except Exception as e:  # renderizador headless pode não existir no ambiente
        print("frames offscreen indisponíveis:", e)
        return []


def main():
    os.makedirs(RESULTS, exist_ok=True)
    cenarios = {
        "parado_3s": dict(vx=0.0, duration=3.0),
        "trote_plano_vx012_10s": dict(vx=0.12, duration=10.0),
        "trote_plano_vx015_10s": dict(vx=0.15, duration=10.0),
        "obstaculos_vx012_12s": dict(vx=0.12, duration=12.0, obstacles=True),
    }
    resultado = {}
    for nome, kw in cenarios.items():
        m, log, _, _ = simulate(record=True, **kw)
        resultado[nome] = m
        print(nome, {k: (round(v, 3) if isinstance(v, float) else v)
                      for k, v in m.items() if k in (
                          "distance_x_m", "fell_at_s", "final_height_m",
                          "roll_rms_deg", "pitch_rms_deg", "tau_p95_nm",
                          "frac_time_above_rated")})
        if nome == "trote_plano_vx012_10s":
            plots(log, os.path.join(RESULTS, "trote_plano.png"))
    m = resultado["trote_plano_vx012_10s"]
    aprovado = (m["distance_x_m"] >= 0.8 and m["fell_at_s"] is None
                and m["final_height_m"] > 0.12)
    resultado["trote_plano_aprovado"] = aprovado
    resultado["frames"] = [os.path.basename(f) for f in
                           frames(os.path.join(RESULTS, "frame"))]
    snapshot_3d(os.path.join(RESULTS, "postura_3d.png"))
    with open(os.path.join(RESULTS, "validacao.json"), "w") as f:
        json.dump(resultado, f, indent=2, ensure_ascii=False)
    print("TROTE NO PLANO:", "APROVADO" if aprovado else "REPROVADO")
    print("resultados em", RESULTS)




def snapshot_3d(path):
    """Diagrama 3D da postura em trote (substituto dos frames sem OpenGL)."""
    import mujoco
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from .run import load_model, initial_state
    from .controller import TrotController
    model = load_model(False)
    data = mujoco.MjData(model)
    initial_state(model, data)
    ctrl = TrotController(model)
    fig = plt.figure(figsize=(10, 4))
    alvos = [3.0, 5.0]
    t = 0.0
    ax_i = 0
    while t < 5.5 and ax_i < len(alvos):
        ramp = min(1.0, max(0.0, (t - 0.7) / 1.0))
        ctrl.apply(model, data, max(0.0, t - 0.7), (0.12 * ramp, 0, 0))
        mujoco.mj_step(model, data)
        t += model.opt.timestep
        if abs(t - alvos[ax_i]) < model.opt.timestep:
            ax = fig.add_subplot(1, 2, ax_i + 1, projection="3d")
            # caixa do corpo (cantos aproximados pela posição central)
            c = data.qpos[:3]
            ax.scatter([c[0]], [c[1]], [c[2]], s=60, label="corpo")
            for nome in ("FL", "FR", "RL", "RR"):
                pts = []
                for parte in ("roll", "thigh", "shin"):
                    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{nome}_{parte}")
                    pts.append(data.xpos[bid])
                sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f"{nome}_foot_site")
                pts.append(data.site_xpos[sid])
                pts = np.array(pts)
                ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], "-o", ms=3, label=nome)
            ax.set_title(f"trote t={alvos[ax_i]:.0f} s")
            ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_zlabel("z [m]")
            ax.set_zlim(0, 0.28)
            ax.legend(fontsize=7)
            ax_i += 1
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path

if __name__ == "__main__":
    main()

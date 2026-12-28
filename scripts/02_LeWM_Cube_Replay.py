"""Replay STEP01 actions in CubeEnv without inference or the expert dataset."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import time

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]


def table(path, n, width):
    a = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    if (a.shape != (n, width + 1) or not np.isfinite(a).all()
            or not np.array_equal(a[:, 0], np.arange(n))):
        raise ValueError(f"Unexpected frame sequence, values or columns in {path}: {a.shape}")
    return a[:, 1:]


def replay(env, mj, init, seed, marker, actions, ref):
    env.reset(seed=seed, options={"state": init.copy()})
    if np.isfinite(marker).all():
        env.set_target_pos(0, marker.copy(), np.array([1., 0., 0., 0.]))
    mj.mj_forward(env._model, env._data)
    frames, states = [], []
    for k in range(len(actions) + 1):
        info = env.compute_ob_info()
        states.append(np.concatenate([np.asarray(info[key]).ravel() for key in (
            "proprio/effector_pos", "proprio/effector_yaw", "proprio/gripper_opening",
            "privileged/block_0_pos", "privileged/block_0_quat")]))
        frames.append(env.render().copy())
        if k < len(actions):
            env.step(actions[k].copy())
    states = np.stack(states)
    if not np.isfinite(states).all():
        raise ValueError("Invalid replay state")
    diff = states - ref
    errors = {name: float(1000 * np.linalg.norm(diff[:, i:i+3], axis=1).max())
              for name, i in (("max_ee_mm", 0), ("max_cube_mm", 5))}
    return np.stack(frames), states, errors


def movie(out, frames, states, origin, fps):
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 18)
    except OSError:
        font = ImageFont.load_default()
    n = len(frames["mpc"])
    video = out / "comparison_full.mp4"
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        import imageio_ffmpeg
        ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
    cmd = [ffmpeg, "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-s", "896x520", "-r", str(fps), "-i", "-", "-an", "-c:v", "libx264",
           "-crf", "16", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(video)]
    names = {0: "initial.png", origin: "branch.png", n-1: "final.png"}
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
        for k in range(n):
            im = Image.new("RGB", (896, 520), "#0c1727")
            draw = ImageDraw.Draw(im)
            phase = "Expert prefix" if k < origin else ("MPC start" if k == origin else "LeWM MPC")
            for x, name, label, color in (
                    (0, "expert", "Aligned Expert", "#ffce80"),
                    (448, "mpc", phase, "#60e5df")):
                y = states[name]
                rise = (y[k, 7] - y[origin, 7]) * 1000
                draw.text((x+14, 9), f"{label}   |   F{k:02d}/{n-1}", color, font=font)
                draw.text((x+14, 38), f"Cube lift vs F{origin}    {rise:+.2f} mm", "white", font=font)
                im.paste(Image.fromarray(frames[name][k]).resize((448, 448)), (x, 72))
            if k in names:
                im.save(out / names[k])
            proc.stdin.write(im.tobytes())
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError("FFmpeg failed")
    return video


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source", default="examples/step01", help="Directory or STEP01 result ID")
    p.add_argument("--gl", choices=["egl", "osmesa"], default="egl")
    p.add_argument("--fps", type=int, default=5)
    a = p.parse_args()
    if a.fps <= 0:
        p.error("fps must be positive")
    src = ROOT / a.source
    if not (src / "summary.json").is_file():
        src = ROOT / "results/step01" / a.source
    meta = json.loads((src / "summary.json").read_text())
    o, g = int(meta["origin"]), int(meta["goal"])
    if not 0 < o < g:
        raise ValueError("Invalid branch or goal")
    with np.load(src / "replay_inputs.npz", allow_pickle=False) as data:
        init = data["initial_state"].copy()
        marker = data["marker"].reshape(3).copy()
        seed = int(data["env_seed"].item()) if "env_seed" in data else int(meta.get("env_seed", 42))
    os.environ["MUJOCO_GL"] = os.environ["PYOPENGL_PLATFORM"] = a.gl
    import mujoco
    from stable_worldmodel.envs.ogbench.cube_env import CubeEnv
    frames, states, errors = {}, {}, {}
    env = CubeEnv(env_type="single", ob_type="states", height=224, width=224)
    try:
        for name, file in (("expert", "expert_actions.csv"), ("mpc", "all_actions.csv")):
            acts = table(src / file, g, 5).astype("f")
            ref = table(src / f"{name}_trajectory.csv", g+1, 12)
            frames[name], states[name], errors[name] = replay(env, mujoco, init, seed, marker, acts, ref)
            errors[name]["final_lift_mm"] = float(1000*(states[name][g,7]-states[name][o,7]))
            print(name, errors[name])
    finally:
        env.close()
        del env
        import gc
        gc.collect()
    out = ROOT / "results/step02" / src.name / str(time.time_ns())
    out.mkdir(parents=True)
    print("OUTPUT", out)
    np.save(out / "mpc_frames.npy", frames["mpc"])
    shutil.copyfile(src / "relative_full.csv", out / "relative_full.csv")
    video = movie(out, frames, states, o, a.fps)
    report = dict(source=str(src), origin=o, goal=g, frame_count=g+1, fps=a.fps,
                  mujoco=mujoco.__version__, replay_vs_step01=errors)
    (out / "summary.json").write_text(json.dumps(report, indent=2, allow_nan=False))
    print("STEP02 COMPLETE", video)


if __name__ == "__main__":
    main()

"""One shot of many simulated Baxters at once: each sim's state logged on its own ROS domain, then rendered
together, as if side by side on one floor, from one camera.

    python -m baxter_mujoco.fleet log OUT.npz            # beside a sim, on its ROS domain, until Ctrl+C
    MUJOCO_GL=egl python -m baxter_mujoco.fleet render OUT.mp4 LOG.npz ... [--speed 4] [--duration 60]

The sims are separate processes, so nothing shares one MuJoCo world: each robot's scene is rendered from the
camera moved by minus that robot's place in the grid (the same image as the robot moved by plus it), and the
renders are composited per pixel by depth. Each robot casts only its own shadows.
"""

import argparse
import signal
import subprocess
import time
from pathlib import Path

import mujoco
import numpy as np

from baxter_mujoco import scenes

SPACING = (2.4, 2.2)  # m between neighbouring robots, along the base's x and y
FLUSH = 30.0  # s between saves of the log, so a killed logger keeps most of its run
RATE = 25.0  # Hz logged, the dataset rate


def log(out):
    """Write the sim's /sim/state (wall time received, qpos) to `out` until SIGINT or SIGTERM."""
    import rclpy
    from sensor_msgs.msg import JointState

    rclpy.init()
    node = rclpy.create_node('fleet_log')
    stamps, rows = [], []

    def on_state(msg):
        now = time.time()
        if not stamps or now - stamps[-1] >= 1.0 / RATE:
            stamps.append(now)
            rows.append(np.asarray(msg.position, float))

    node.create_subscription(JointState, '/sim/state', on_state, 10)

    def save():
        if rows:
            np.savez(out, t=np.array(stamps), qpos=np.stack(rows))

    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.append(True))
    last = time.monotonic()
    while not stop:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.monotonic() - last > FLUSH:
            save()
            last = time.monotonic()
    save()
    print(f'{len(rows)} states -> {out}', flush=True)


def grid(n):
    """Base-frame offsets of n robots, in rows of up to five."""
    cols = min(n, 5)
    rows = -(-n // cols)
    return [
        np.array([(r - (rows - 1) / 2) * SPACING[0], (c - (cols - 1) / 2) * SPACING[1], 0.0])
        for r in range(rows)
        for c in range(cols)
    ][:n]


def render(out, logs, width, height, fps, speed, start, duration, azimuth, elevation, distance, fovy):
    """The logged sims side by side, as an H.264 mp4 at `fps`, `speed` times real time."""
    from baxter_mujoco.cameras import Rig

    data = [np.load(p) for p in logs]
    t0 = max(d['t'][0] for d in data) + start
    t1 = min(d['t'][-1] for d in data)
    if duration:
        t1 = min(t1, t0 + duration)
    if t1 <= t0:
        raise SystemExit('the logs do not overlap in time')
    times = np.arange(t0, t1, speed / fps)

    rig = Rig('cup')
    m, d = rig.m, rig.d
    m.vis.global_.offwidth, m.vis.global_.offheight = max(width, 640), max(height, 480)
    m.vis.global_.fovy = fovy
    for g in range(m.ngeom):
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ''
        if 'wall' in name:  # the arena's walls would hide the neighbours
            m.geom_group[g] = 5
        elif name == 'floor':  # one floor under the whole grid, not an edge between robots
            m.geom_size[g, :2] *= 6
    option = mujoco.MjvOption()
    option.geomgroup[0] = 0  # collision geoms
    option.sitegroup[:] = 0  # robosuite's grip-site guides
    pb, Rb = scenes.base_pose(rig.env)
    offsets = [Rb @ o for o in grid(len(data))]  # world frame
    centre = pb + Rb @ np.array([scenes.TABLE_CENTER[0] - 0.2, 0.0, scenes.TABLE_TOP])
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.azimuth, camera.elevation, camera.distance = azimuth, elevation, distance

    colour = mujoco.Renderer(m, height, width)
    depth = mujoco.Renderer(m, height, width)
    depth.enable_depth_rendering()
    ffmpeg = subprocess.Popen(
        ['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{width}x{height}',
         '-r', str(fps), '-i', '-', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '18', '-preset', 'slow', str(out)],
        stdin=subprocess.PIPE,
    )  # fmt: skip
    for k, t in enumerate(times):
        frame = np.zeros((height, width, 3), np.uint8)
        nearest = np.full((height, width), np.inf, np.float32)
        for log_, offset in zip(data, offsets):
            i = min(np.searchsorted(log_['t'], t), len(log_['t']) - 1)
            rig.pose(log_['qpos'][i])
            camera.lookat[:] = centre - offset  # the camera moved by minus the robot's place
            for r in (colour, depth):
                r.update_scene(d, camera=camera, scene_option=option)
            rgb, z = colour.render(), depth.render()
            closer = z < nearest
            frame[closer], nearest[closer] = rgb[closer], z[closer]
        ffmpeg.stdin.write(frame.tobytes())
        if k % (fps * 10) == 0:
            print(f'{k}/{len(times)} frames', flush=True)
    ffmpeg.stdin.close()
    ffmpeg.wait()
    print(f'{len(times)} frames ({len(times) / fps:.0f} s) -> {out}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest='mode', required=True)
    lg = sub.add_parser('log')
    lg.add_argument('out', type=Path)
    rd = sub.add_parser('render')
    rd.add_argument('out', type=Path)
    rd.add_argument('logs', type=Path, nargs='+')
    rd.add_argument('--size', type=int, nargs=2, default=(1920, 1080), metavar=('W', 'H'))
    rd.add_argument('--fps', type=int, default=30)
    rd.add_argument('--speed', type=float, default=1.0, help='times real time')
    rd.add_argument('--start', type=float, default=0.0, help='s after all logs have begun')
    rd.add_argument('--duration', type=float, default=0.0, help='s of sim time (0: until a log ends)')
    rd.add_argument('--azimuth', type=float, default=225.0, help='deg: from in front of the robots, on their left')
    rd.add_argument('--elevation', type=float, default=-35.0, help='deg')
    rd.add_argument('--distance', type=float, default=18.0, help='m from the grid centre')
    rd.add_argument('--fovy', type=float, default=22.0, help='deg: narrow, from far away, for a near-isometric look')
    a, _ = parser.parse_known_args()
    if a.mode == 'log':
        log(a.out)
    else:
        render(a.out, a.logs, *a.size, a.fps, a.speed, a.start, a.duration, a.azimuth, a.elevation, a.distance, a.fovy)


if __name__ == '__main__':
    main()

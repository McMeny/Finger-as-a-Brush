"""
Drive the fab_sim car along a path drawn with the finger brush.

Three ways to get the path:
    drive_drawn_path --csv strokes/my_stroke.csv [--stroke N]   # a saved stroke
    drive_drawn_path --demo                                      # built-in test stroke
    drive_drawn_path --ros                                       # wait for /brush/path

Run it either way:
    ros2 run fab_brush drive_drawn_path --demo          # after colcon build + source
    python3 -m fab_brush.drive_drawn_path --demo        # from src/fab_brush, no build

Steering and speed use YOUR controllers: the pure_pursuit and PID classes from
fab_sim/bicycle_model.py, loaded straight from that file (see
user_controllers.py; your file is not modified). PID gains are the ones your
script uses: PID(3.0, 5.0, 0).
"""

import argparse
import os
import sys
import time
from types import SimpleNamespace

import numpy as np

from fab_brush.analytics import compute_cost, cost_title, plot_cost_column
from fab_brush.path_builder import (build_car_path, describe, load_strokes,
                                    make_demo_stroke, pick_stroke)

try:
    from fab_sim.reference_path import load_model_with_path
except ImportError:   # running from source without a colcon build
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                    '..', '..', 'fab_sim'))
    from fab_sim.reference_path import load_model_with_path

from fab_brush.user_controllers import load_user_classes

PID_GAINS = (3.0, 5.0, 0)      # same as controller_2 = PID(3.0, 5.0, 0) in bicycle_model.py


class PathProgress:
    """Tracks the closest waypoint along the path, to know when the end is reached. Does not steer."""

    def __init__(self, path):
        self.path = path
        self.idx = 0

    def update(self, x, y):
        window = self.path[self.idx:self.idx + 50]
        self.idx += int(np.argmin(np.hypot(window[:, 0] - x, window[:, 1] - y)))


def distance_to_path(px, py, path):
    a, b = path[:-1], path[1:]
    ab = b - a
    t = np.clip(((px - a[:, 0]) * ab[:, 0] + (py - a[:, 1]) * ab[:, 1])
                / np.maximum(np.sum(ab ** 2, axis=1), 1e-12), 0.0, 1.0)
    return float(np.min(np.hypot(a[:, 0] + t * ab[:, 0] - px, a[:, 1] + t * ab[:, 1] - py)))


# ---------------------------------------------------------------- simulation

def drive(path, speed=0.6, show_viewer=True, realtime=True, bridge=None):
    """Drive the car along `path`. With `bridge` (a MatlabBridge), MATLAB/Simulink steers."""
    import mujoco

    from fab_brush.analytics import run_summary
    from fab_brush.matlab_bridge import BridgeController, BridgeQuit

    stop_reason = 'done'

    model, data, path = load_model_with_path(path)
    dt = model.opt.timestep
    user = load_user_classes()
    print(f'Using your pure_pursuit and PID from {user["file"]}')
    pp = user['pure_pursuit'](path[:, 0], path[:, 1])
    pid = user['PID'](*PID_GAINS)
    progress = PathProgress(path)
    car = SimpleNamespace(x=0.0, y=0.0, theta=0.0, vel=0.0)   # what pure_pursuit reads
    log = {k: [] for k in ('t', 'x', 'y', 'err', 'delta', 'vel')}
    path_len = float(np.sum(np.hypot(*np.diff(path, axis=0).T)))
    timeout = 3.0 * path_len / max(speed, 0.05) + 5.0

    x, y, theta, vel = path[0, 0], path[0, 1], 0.0, 0.0
    steps_per_frame = max(int(round((1 / 60) / dt)), 1)   # draw at ~60 fps

    external = None
    if bridge is not None:
        bridge.connect(path, closed=False, speed=speed)
        external = BridgeController(bridge, dt)

    viewer = None
    if show_viewer:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(model, data)

    try:
        wall0 = time.perf_counter()
        done = False
        while not done:
            if viewer is not None and not viewer.is_running():
                break
            for _ in range(steps_per_frame):
                progress.update(x, y)
                at_end = (progress.idx == len(path) - 1
                          and np.hypot(x - path[-1, 0], y - path[-1, 1]) < 0.05)
                if at_end or data.time > timeout:
                    done = True
                    break

                target, drive_cmd = speed, None
                if external is not None:   # MATLAB/Simulink steers
                    delta, target, drive_cmd = external(data.time, x, y, theta, vel)
                else:                      # your pure_pursuit steers
                    car.x, car.y, car.theta, car.vel = x, y, theta, vel
                    delta = float(np.clip(pp.next_state(car), -0.5, 0.5))
                data.ctrl[0] = (drive_cmd if drive_cmd is not None
                                else pid.regulator(vel, target, dt))
                data.ctrl[1] = data.ctrl[2] = delta
                mujoco.mj_step(model, data)

                x, y = data.sensor('rear_axle_pos').data[:2]
                w, qx, qy, qz = data.sensor('car_quat').data
                theta = np.arctan2(2 * (w * qz + qx * qy), 1 - 2 * (qy ** 2 + qz ** 2))
                vel = data.sensor('car_vel').data[0]

                log['t'].append(data.time)
                log['x'].append(x)
                log['y'].append(y)
                log['err'].append(distance_to_path(x, y, path))
                log['delta'].append(delta)
                log['vel'].append(vel)

            if viewer is not None:
                viewer.sync()
                if realtime:
                    lag = data.time - (time.perf_counter() - wall0)
                    if lag > 0:
                        time.sleep(lag)
        if data.time > timeout:
            print(f'Stopped after {timeout:.0f} s timeout without reaching the end.')
    except BridgeQuit as e:
        stop_reason = f'stopped in MATLAB ({e})'
        print(f'Run {stop_reason}.')
    finally:
        if viewer is not None:
            viewer.close()
        if bridge is not None:
            bridge.stop(stop_reason, run_summary(log['t'], log['err'], log['vel'], log['delta'],
                                                 speed))

    out = {k: np.array(v) for k, v in log.items()}
    out['path'] = path
    out['speed'] = speed
    return out


def plot(result, title, save_to=None):
    import matplotlib.pyplot as plt

    C_TRACK, C_STEER, C_SPEED = '#257de0', '#f47230', '#00a888'
    C_PATH, C_REF, C_TEXT = '#c4c4c4', '#8a8a8a', '#666666'
    plt.rcParams.update({
        'font.size': 10, 'axes.titlesize': 11, 'axes.titleweight': 'bold',
        'axes.titlelocation': 'left', 'axes.labelcolor': C_TEXT,
        'xtick.color': C_TEXT, 'ytick.color': C_TEXT, 'axes.edgecolor': '#d0d0d0',
        'axes.spines.top': False, 'axes.spines.right': False,
        'axes.grid': True, 'grid.color': '#ececec', 'grid.linewidth': 0.8,
        'lines.linewidth': 2, 'legend.frameon': False,
    })
    r, path = result, result['path']
    if len(r['t']) == 0:
        print('Nothing was logged (viewer closed straight away?).')
        return
    err_mm = 1000 * r['err']

    cost = compute_cost(r['err'], r['vel'], r['delta'], r['speed'])

    fig = plt.figure(figsize=(16, 8.5), constrained_layout=True)
    gs = fig.add_gridspec(3, 3, width_ratios=[1.35, 1, 1])
    ax_traj = fig.add_subplot(gs[:, 0])
    ax_err = fig.add_subplot(gs[0, 1])
    ax_d = fig.add_subplot(gs[1, 1], sharex=ax_err)
    ax_v = fig.add_subplot(gs[2, 1], sharex=ax_err)
    cost_axes = [fig.add_subplot(gs[k, 2], sharex=ax_err) for k in range(3)]
    fig.suptitle(f'{title}  |  {cost_title(cost)}', fontsize=13, fontweight='bold',
                 x=0.01, ha='left')

    ax_traj.plot(path[:, 0], path[:, 1], color=C_PATH, lw=6, solid_capstyle='round',
                 label='drawn path')
    ax_traj.plot(r['x'], r['y'], color=C_TRACK, label='rear axle')
    ax_traj.plot(r['x'][0], r['y'][0], 'o', ms=8, color=C_TRACK, mec='white', mew=2)
    ax_traj.plot(r['x'][-1], r['y'][-1], 's', ms=8, color=C_TRACK, mec='white', mew=2)
    ax_traj.set_aspect('equal', adjustable='datalim')
    ax_traj.set_xlabel('x (m)')
    ax_traj.set_ylabel('y (m)')
    ax_traj.set_title('Trajectory')
    ax_traj.legend(loc='upper left')
    ax_traj.text(0.98, 0.02,
                 f'cross-track error\nmean {err_mm.mean():.1f} mm\n'
                 f'RMS {np.sqrt(np.mean(err_mm ** 2)):.1f} mm\nmax {err_mm.max():.1f} mm',
                 transform=ax_traj.transAxes, ha='right', va='bottom', color=C_TEXT,
                 bbox=dict(boxstyle='round,pad=0.5', fc='#f7f7f7', ec='none'))

    ax_err.plot(r['t'], err_mm, color=C_TRACK)
    ax_err.set_title('Cross-track error')
    ax_err.set_ylabel('error (mm)')
    ax_err.set_ylim(bottom=0)

    ax_d.plot(r['t'], r['delta'], color=C_STEER)
    for lim in (0.5, -0.5):
        ax_d.axhline(lim, color=C_REF, lw=1)
    ax_d.text(r['t'][-1], 0.5, 'steering limit', ha='right', va='bottom', color=C_TEXT, fontsize=9)
    ax_d.set_title('Steering angle')
    ax_d.set_ylabel('delta (rad)')
    ax_d.set_ylim(-0.6, 0.6)

    ax_v.plot(r['t'], r['vel'], color=C_SPEED)
    ax_v.axhline(r['speed'], color=C_REF, lw=1)
    ax_v.text(r['t'][-1], r['speed'], 'target', ha='right', va='bottom', color=C_TEXT, fontsize=9)
    ax_v.set_title('Speed (PID)')
    ax_v.set_ylabel('speed (m/s)')
    ax_v.set_ylim(0, max(1.2 * r['speed'], 0.1))
    ax_v.set_xlabel('time (s)')
    for ax in (ax_err, ax_d):
        ax.tick_params(labelbottom=False)
    plot_cost_column(cost_axes, r['t'], cost)
    if save_to:   # e.g. for MATLAB to show; no window, so the sim can exit
        fig.savefig(save_to, dpi=110)
        plt.close(fig)
        print(f'Saved plot to {save_to}')
    else:
        plt.show()


# ---------------------------------------------------------------- path sources

def wait_for_ros_path(topic='/brush/path'):
    """Block until one nav_msgs/Path arrives on `topic`; return it as (N, 2)."""
    import rclpy
    from nav_msgs.msg import Path

    rclpy.init()
    node = rclpy.create_node('drive_drawn_path')
    got = {}
    node.create_subscription(
        Path, topic,
        lambda msg: got.setdefault('path', np.array(
            [[p.pose.position.x, p.pose.position.y] for p in msg.poses])), 1)
    print(f'Waiting for a path on {topic} ... (draw a stroke and lift your finger)')
    try:
        while 'path' not in got and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return got.get('path')


def main():
    ap = argparse.ArgumentParser(description='Drive the fab_sim car along a finger-drawn path.')
    src = ap.add_mutually_exclusive_group()
    src.add_argument('--csv', help='stroke CSV from brush_bridge.py or python/eval.py')
    src.add_argument('--demo', action='store_true', help='built-in demo stroke (default)')
    src.add_argument('--ros', action='store_true', help='wait for a path on /brush/path')
    ap.add_argument('--stroke', type=int, help='stroke id in the CSV (default: the longest)')
    ap.add_argument('--size', type=float, default=1.5, help='drawing size at car scale (m)')
    ap.add_argument('--smooth', type=float, default=0.25, help='smoothing window (m)')
    ap.add_argument('--no-fit', action='store_true', help="don't auto-enlarge tight drawings")
    ap.add_argument('--speed', type=float, default=0.6, help='target speed (m/s)')
    ap.add_argument('--no-viewer', action='store_true', help='skip the MuJoCo window')
    ap.add_argument('--controller', choices=['python', 'matlab'], default='python',
                    help='who steers: the built-in Python controller, or MATLAB/Simulink '
                         'over the UDP bridge (see matlab_bridge.py)')
    ap.add_argument('--port', type=int, default=5010, help='UDP port for --controller matlab')
    ap.add_argument('--save-plot', metavar='FILE',
                    help='save the analytics figure to FILE instead of showing it')
    ap.add_argument('--ctrl-rate', type=float, default=50.0,
                    help='control rate in Hz for --controller matlab')
    args, _ = ap.parse_known_args()

    if args.ros:
        path = wait_for_ros_path()   # brush_node has already cleaned it up
        if path is None or len(path) < 2:
            return
        print(f'Got a path with {len(path)} points.')
        name = 'ROS /brush/path'
    else:
        if args.csv:
            raw = pick_stroke(load_strokes(args.csv), args.stroke)
            name = os.path.basename(args.csv)
        else:
            raw, name = make_demo_stroke(), 'demo stroke'
        path, info = build_car_path(raw, size=args.size, smooth=args.smooth, fit=not args.no_fit)
        print(describe(info))

    bridge = None
    if args.controller == 'matlab':
        from fab_brush.matlab_bridge import MatlabBridge
        bridge = MatlabBridge(port=args.port, ctrl_rate=args.ctrl_rate)
        name += ' (MATLAB controller)'
    result = drive(path, speed=args.speed, show_viewer=not args.no_viewer, bridge=bridge)
    if len(result['err']):
        e = 1000 * result['err']
        print(cost_title(compute_cost(result['err'], result['vel'], result['delta'], args.speed)))
        print(f'mean error {e.mean():.1f} mm, RMS {np.sqrt(np.mean(e ** 2)):.1f} mm, '
              f'max {e.max():.1f} mm, time {result["t"][-1]:.1f} s')
    plot(result, f'Finger-brush path: {name}', save_to=args.save_plot)


if __name__ == '__main__':
    main()

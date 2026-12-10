import numpy as np
import math as math
import mujoco.viewer
from fab_sim.reference_path import load_model_with_path, make_polyline_path
import time
import matplotlib.pyplot as plt
from fab_sim.oval_path import make_oval_path
import argparse
from fab_sim.PID import PID
from fab_sim.pure_pursuit import pure_pursuit

# MATLAB bridge (optional): who steers. Default: your pure_pursuit below.
#   python3 -m fab_sim.bicycle_model                       -> pure_pursuit steers
#   python3 -m fab_sim.bicycle_model --controller matlab   -> MATLAB steers (press Run there)
ap = argparse.ArgumentParser()
ap.add_argument('--controller', choices=['python', 'matlab'], default='python')
ap.add_argument('--port', type=int, default=5010)
ap.add_argument('--ctrl-rate', type=float, default=50.0)
ap.add_argument('--save-plot', default=None)   # MATLAB asks for the figure as a file
args, _ = ap.parse_known_args()

log_t, log_x, log_y, log_err, log_delta, log_velocity = [], [], [], [], [], []

model, data, path = load_model_with_path(make_oval_path(laps = 1))


def distance_to_path(px, py, path):
    """Shortest distance from (px, py) to the path's line segments (not just its waypoints)."""
    a, b = path[:-1], path[1:]
    ab = b - a
    t = np.clip(((px - a[:, 0]) * ab[:, 0] + (py - a[:, 1]) * ab[:, 1]) / np.sum(ab**2, axis=1), 0.0, 1.0)
    return np.min(np.hypot(a[:, 0] + t * ab[:, 0] - px, a[:, 1] + t * ab[:, 1] - py))

class Car:
    def __init__(self, init_x = -0.08, init_y = 0, init_theta = 0, dt = 0.002, init_vel = 0, init_wheel_angle = 0.0, init_steering_angle = 0.0):
        self.x = init_x
        self.y = init_y
        self.theta = init_theta
        self.dt = dt
        self.vel = init_vel
        self.wheel_angle = init_wheel_angle
        self.steering_angle = init_steering_angle
        self.max_steer = 0.5
        self.wheelbase = 0.16
        self.a = 1
        self.b = 0

    
    def rear_wheel_coord(self):
        return self.x, self.y
    
    def wheel_steer_angle(self, steering_wheel_angle):
        return self.a * (steering_wheel_angle - self.b)
    
    def next_state(self, accel = 0):
        dx = (self.vel * math.cos(self.theta)) *self.dt
        dy = (self.vel * math.sin(self.theta)) * self.dt
        d_th = ((self.vel * math.tan(self.wheel_angle)) / self.wheelbase) * self.dt
        d_v = (accel) * self.dt
        return dx, dy, d_th, d_v
    
    def latest_state(self, dx, dy, d_th, d_v):
        self.x += dx
        self.y += dy
        self.theta += d_th
        self.vel += d_v

            
            
car = Car(dt = model.opt.timestep)

controller_1 = pure_pursuit(path[:,0], path[:,1])

controller_2 = PID(3.0, 5.0, 0)

# MATLAB bridge: connect to MATLAB, which then steers instead of controller_1
matlab = None

if args.controller == 'matlab':
    from fab_brush.matlab_bridge import MatlabBridge, BridgeController, BridgeQuit
    bridge = MatlabBridge(port=args.port, ctrl_rate=args.ctrl_rate)
    bridge.connect(path, closed=False, speed=1.0)   # MATLAB gets the path + target speed
    matlab = BridgeController(bridge, model.opt.timestep)

with mujoco.viewer.launch_passive(model, data) as viewer:

  # Enable wireframe rendering of the entire scene.
  viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_WIREFRAME] = 1
  viewer.sync()

  while viewer.is_running():
    
    # code for moving the car forward
    
    matlab_drive = None
    if matlab is None:
        delta = controller_1.next_state(car)
        target_speed = 1
    else:   # MATLAB bridge: MATLAB sends steering + target speed (+ motor command, if it does speed control)
        try:
            delta, target_speed, matlab_drive = matlab(data.time, car.x, car.y, car.theta, car.vel)
        except BridgeQuit:   # Stop / Ctrl+C / error in MATLAB
            break
    car.wheel_angle = delta
    #car.latest_state(*car.next_state())
    
    if np.hypot(car.x - path[-1, 0], car.y - path[-1, 1]) < 0.02:
        break
    
    #car_cos, car_sin = np.cos(car.theta), np.sin(car.theta)
    #qpos = data.joint('car_free').qpos
    #qpos[0] = car.x + 0.08 * car_cos
    #qpos[1] = car.y + 0.08 * car_sin
    #qpos[2] = 0.035
    #qpos[3:7] = [np.cos(car.theta / 2), 0, 0, np.sin(car.theta / 2)]
    
    qvel = data.joint('car_free').qvel
    
    
    # for writing the control for desired speed of 1 m/s
    if matlab_drive is None:
        data.ctrl[0] = controller_2.regulator(car.vel, target_speed, model.opt.timestep)
    else:   # MATLAB bridge: MATLAB's own speed controller drives the motor
        data.ctrl[0] = np.clip(matlab_drive, -1.0, 1.0)
    # for writing the control for the front left and right wheel steering angles
    data.ctrl[1], data.ctrl[2] = np.clip(delta, -0.5, 0.5), np.clip(delta, -0.5, 0.5) 
    
    
    # Step the physics.
    mujoco.mj_step(model, data)
    time.sleep(car.dt)
    
    car.x, car.y = data.sensor('rear_axle_pos').data[0], data.sensor('rear_axle_pos').data[1]
    w, qx, qy, qz = data.sensor('car_quat').data
    car.theta = np.arctan2(2*(w*qz + qx * qy), 1 - 2 * (qy**2 + qz ** 2))
    car.vel = data.sensor('car_vel').data[0]
    
    err = distance_to_path(car.x, car.y, path)
    
    log_t.append(data.time)
    log_x.append(car.x)
    log_y.append(car.y)
    log_err.append(err)
    log_delta.append(delta)
    log_velocity.append(car.vel)
    
    viewer.sync()

t = np.array(log_t)
err = np.array(log_err)
vel = np.array(log_velocity)
delta = np.array(log_delta)
vel_ref = 1.0

# One number per cost term, for the whole run
tracking = np.sqrt(np.mean(err**2))                 # RMS cross-track error (m)
speed_err = np.sqrt(np.mean((vel - vel_ref)**2))    # RMS speed error (m/s)
smoothness = np.sqrt(np.mean(np.diff(delta)**2))    # RMS steering change per step (rad)

# Running RMS over time: each curve ends at the value used in the cost
n = np.arange(1, len(t) + 1)
run_track = np.sqrt(np.cumsum(err**2) / n)
run_speed = np.sqrt(np.cumsum((vel - vel_ref)**2) / n)
run_smooth = np.sqrt(np.cumsum(np.r_[0.0, np.diff(delta)]**2) / n)

W_TRACK, W_SPEED, W_SMOOTH = 100.0, 1.0, 10.0
cost = W_TRACK*tracking + W_SPEED*speed_err + W_SMOOTH*smoothness

print(f"cost {cost:.4f} = "
      f"track {W_TRACK*tracking:.4f} + speed {W_SPEED*speed_err:.4f} "
      f"+ smooth {W_SMOOTH*smoothness:.4f}")

print(f"mean error {1000*err.mean():.1f} mm, RMS {1000*np.sqrt((err**2).mean()):.1f} mm, max {1000*err.max():.1f} mm")

# Lap times: a lap ends each time the rear axle crosses the start line going forward
# (x passes the path's start x, close to its start y). With one lap the path stops
# just before the start line, so that lap ends when the car reaches the path's end.
x0, y0 = path[0]
xs, ys = np.array(log_x), np.array(log_y)
cross = np.flatnonzero((xs[:-1] < x0) & (xs[1:] >= x0) & (np.abs(ys[1:] - y0) < 0.2) & (t[1:] > 0.5)) + 1
lap_ends = list(t[cross])
if not lap_ends and np.hypot(xs[-1] - path[-1, 0], ys[-1] - path[-1, 1]) < 0.05:
    lap_ends = [t[-1]]
lap_times = np.diff([0.0] + lap_ends)
print("lap times: " + (", ".join(f"{lt:.2f} s" for lt in lap_times) if len(lap_times) else "no lap completed"))

if matlab is not None:   # MATLAB bridge: tell MATLAB the run is over, with the results
    from fab_brush.analytics import run_summary
    bridge.stop('done', run_summary(t, err, vel, delta, vel_ref,
                                    lap_times=[float(lt) for lt in lap_times]))

# ---------------------------------------------------------------- plots
C_TRACK, C_STEER, C_SPEED = '#257de0', '#f47230', '#00a888'   # one colour per quantity
C_PATH, C_REF, C_TEXT = '#c4c4c4', '#8a8a8a', '#666666'

plt.rcParams.update({
    'font.size': 10, 'axes.titlesize': 11, 'axes.titleweight': 'bold',
    'axes.titlelocation': 'left', 'axes.labelcolor': C_TEXT,
    'xtick.color': C_TEXT, 'ytick.color': C_TEXT,
    'axes.edgecolor': '#d0d0d0', 'axes.spines.top': False, 'axes.spines.right': False,
    'axes.grid': True, 'grid.color': '#ececec', 'grid.linewidth': 0.8,
    'lines.linewidth': 2, 'legend.frameon': False,
})

fig = plt.figure(figsize=(15, 8.5), constrained_layout=True)
gs = fig.add_gridspec(3, 3, width_ratios=[1.35, 1, 1])
ax_traj = fig.add_subplot(gs[:, 0])
ax_err = fig.add_subplot(gs[0, 1])
ax_delta = fig.add_subplot(gs[1, 1], sharex=ax_err)
ax_vel = fig.add_subplot(gs[2, 1], sharex=ax_err)
ax_ctrack = fig.add_subplot(gs[0, 2], sharex=ax_err)
ax_cspeed = fig.add_subplot(gs[1, 2], sharex=ax_err)
ax_csmooth = fig.add_subplot(gs[2, 2], sharex=ax_err)

fig.suptitle(f"Pure pursuit + PID speed control  |  cost {cost:.3f} = "
             f"track {W_TRACK*tracking:.3f} + speed {W_SPEED*speed_err:.3f} + smooth {W_SMOOTH*smoothness:.3f}"
             + ("\nlap times: " + "  ".join(f"L{i + 1} {lt:.2f} s" for i, lt in enumerate(lap_times))
                if len(lap_times) else ""),
             fontsize=13, fontweight='bold', x=0.01, ha='left')

# Trajectory
ax_traj.plot(path[:, 0], path[:, 1], color=C_PATH, lw=6, solid_capstyle='round', label='reference path')
ax_traj.plot(log_x, log_y, color=C_TRACK, lw=2, label='rear axle')
ax_traj.plot(log_x[0], log_y[0], 'o', ms=8, color=C_TRACK, mec='white', mew=2)
ax_traj.plot(log_x[-1], log_y[-1], 's', ms=8, color=C_TRACK, mec='white', mew=2)
ax_traj.annotate('start', (log_x[0], log_y[0]), xytext=(0, -16), textcoords='offset points', ha='center', color=C_TEXT)
ax_traj.annotate('end', (log_x[-1], log_y[-1]), xytext=(0, 10), textcoords='offset points', ha='center', color=C_TEXT)
ax_traj.set_aspect('equal', adjustable='datalim')
ax_traj.set_xlabel('x (m)')
ax_traj.set_ylabel('y (m)')
ax_traj.set_title('Trajectory')
ax_traj.legend(loc='upper left')
ax_traj.text(0.98, 0.02,
             f"cross-track error\nmean {1000*err.mean():.1f} mm\nRMS {1000*tracking:.1f} mm\nmax {1000*err.max():.1f} mm",
             transform=ax_traj.transAxes, ha='right', va='bottom', color=C_TEXT,
             bbox=dict(boxstyle='round,pad=0.5', fc='#f7f7f7', ec='none'))

# Signals over time (middle column)
ax_err.plot(t, 1000 * err, color=C_TRACK)
ax_err.set_title('Cross-track error')
ax_err.set_ylabel('error (mm)')
ax_err.set_ylim(bottom=0)

ax_delta.plot(t, delta, color=C_STEER)
for lim in (0.5, -0.5):
    ax_delta.axhline(lim, color=C_REF, lw=1)
ax_delta.text(t[-1], 0.5, 'steering limit', ha='right', va='bottom', color=C_TEXT, fontsize=9)
ax_delta.set_title('Steering angle')
ax_delta.set_ylabel('delta (rad)')
ax_delta.set_ylim(-0.6, 0.6)

ax_vel.plot(t, vel, color=C_SPEED)
ax_vel.axhline(vel_ref, color=C_REF, lw=1)
ax_vel.text(t[-1], vel_ref, 'target', ha='right', va='bottom', color=C_TEXT, fontsize=9)
ax_vel.set_title('Speed (PID)')
ax_vel.set_ylabel('speed (m/s)')
ax_vel.set_ylim(0, 1.2)
ax_vel.set_xlabel('time (s)')

# Cost terms (right column): running RMS, each ends at the value used in the cost
for ax, y, c, title, unit, scale in [
        (ax_ctrack, run_track, C_TRACK, 'Tracking term', 'mm', 1000),
        (ax_cspeed, run_speed, C_SPEED, 'Speed term', 'm/s', 1),
        (ax_csmooth, run_smooth, C_STEER, 'Steering smoothness term', 'rad/step', 1)]:
    ax.plot(t, scale * y, color=c)
    ax.plot(t[-1], scale * y[-1], 'o', ms=6, color=c, mec='white', mew=1.5)
    ax.annotate(f'{scale * y[-1]:.3g}', (t[-1], scale * y[-1]), xytext=(-6, 8),
                textcoords='offset points', ha='right', color=C_TEXT, fontsize=9)
    ax.set_title(title)
    ax.set_ylabel(f'running RMS ({unit})')
    ax.set_ylim(bottom=0)
ax_csmooth.set_xlabel('time (s)')

for ax in (ax_err, ax_delta, ax_ctrack, ax_cspeed):
    ax.tick_params(labelbottom=False)

if args.save_plot:   # MATLAB bridge: save your figure so MATLAB can show it
    fig.savefig(args.save_plot, dpi=110)
plt.show()

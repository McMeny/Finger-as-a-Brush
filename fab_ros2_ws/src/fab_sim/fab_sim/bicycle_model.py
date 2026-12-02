import numpy as np
import math as math
import mujoco.viewer
from fab_sim.reference_path import load_model_with_path, make_polyline_path
import time
import matplotlib.pyplot as plt

log_t, log_x, log_y, log_err, log_delta, log_velocity = [], [], [], [], [], []

model, data, path = load_model_with_path(make_polyline_path())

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
        
        

class pure_pursuit():
    def __init__(self, init_wypt_x, init_wypt_y, init_target_wypt_id = 0, init_ld = 0.0, Kdd = 0.25):
        self.wypt_x = init_wypt_x
        self.wypt_y = init_wypt_y
        self.target_wypt_id = init_target_wypt_id
        self.lookahead = init_ld
        self.min_ld = 0.2
        self.max_ld = 0.3
        self.wheelbase = 0.16
        self.max_steer = 0.5
        self.Kdd = Kdd
    
    def find_target_point(self, car):
        
        for i in range(self.target_wypt_id, len(self.wypt_x)):
            dx = self.wypt_x[i] - car.x
            dy = self.wypt_y[i] - car.y
            dist = np.hypot(dx, dy)
            
            if dist >= self.lookahead:
                self.target_wypt_id = i
                return self.wypt_x[i], self.wypt_y[i]

        return self.wypt_x[-1], self.wypt_y[-1]            

    def next_state(self, car):
        self.lookahead = np.clip(self.Kdd * car.vel, self.min_ld, self.max_ld)
        
        x_tp, y_tp = self.find_target_point(car)
        
        xtp_distance = x_tp - car.x
        ytp_distance = y_tp - car.y
        
        alpha = np.arctan2(ytp_distance, xtp_distance) - car.theta
        alpha = np.arctan2(np.sin(alpha), np.cos(alpha))
        
        pre_delta = np.arctan((2 * self.wheelbase * np.sin(alpha)) / self.lookahead)
        delta = np.clip(pre_delta, -self.max_steer, self.max_steer)
        return delta

class PID():
    def __init__(self, Kp = 0, Ki = 0, Kd = 0):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.int_sig = 0.0
        self.prev_error = None
        
    
    def regulator(self, measured_speed, goal_speed, dt):
        speed_error = goal_speed - measured_speed
        prop_sig = speed_error * self.Kp
        

        self.int_sig += speed_error * dt
        integral_part = self.Ki * self.int_sig
        
        u_output = prop_sig + integral_part
        
        if self.prev_error is None:
            derivative_part = 0.0
        else:
            derivative_part = self.Kd * (speed_error - self.prev_error) / dt 
        self.prev_error = speed_error
        
        u_output = prop_sig + integral_part + derivative_part
        return max(-1.0, min(1.0, u_output))
            
            
car = Car(dt = model.opt.timestep)

controller_1 = pure_pursuit(path[:,0], path[:,1])

controller_2 = PID(3.0, 5.0, 0.0)

with mujoco.viewer.launch_passive(model, data) as viewer:

  # Enable wireframe rendering of the entire scene.
  viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_WIREFRAME] = 1
  viewer.sync()

  while viewer.is_running():
    
    # code for moving the car forward
    
    delta = controller_1.next_state(car)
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
    
    
    # for writing the control for desired speed of 0.5 m/s
    data.ctrl[0] = controller_2.regulator(car.vel, 0.5, model.opt.timestep)
    # for writing the control for the front left and right wheel steering angles
    data.ctrl[1], data.ctrl[2] = np.clip(delta, -0.5, 0.5), np.clip(delta, -0.5, 0.5) 
    
    
    # Step the physics.
    mujoco.mj_step(model, data)
    time.sleep(car.dt)
    
    car.x, car.y = data.sensor('rear_axle_pos').data[0], data.sensor('rear_axle_pos').data[1]
    w, qx, qy, qz = data.sensor('car_quat').data
    car.theta = np.arctan2(2*(w*qz + qx * qy), 1 - 2 * (qy**2 + qz ** 2))
    car.vel = data.sensor('car_vel').data[0]
    
    err = np.min(np.hypot(path[:, 0] - car.x, path[:, 1] - car.y))
    log_t.append(data.time)
    log_x.append(car.x)
    log_y.append(car.y)
    log_err.append(err)
    log_delta.append(delta)
    log_velocity.append(car.vel)
    
    viewer.sync()

err = np.array(log_err)
print(f"mean error {1000*err.mean():.1f} mm, RMS {1000*np.sqrt((err**2).mean()):.1f} mm, max {1000*err.max():.1f} mm")

fig, ax = plt.subplots(1,4, figsize = (15, 4))

ax[0].plot(path[:,0], path[:,1], 'g-', lw = 3, label = 'path')
ax[0].plot(log_x, log_y, 'b--', label = 'rear axle')
ax[0].set_aspect('equal'); ax[0].set_xlabel('x (m)')
ax[0].set_ylabel('y (m)')
ax[0].set_title('Trajectory')
ax[0].legend()
ax[0].grid()

ax[1].plot(log_t, 1000 * err)
ax[1].set_xlabel('time (s)')
ax[1].set_ylabel('error (mm)')
ax[1].set_title('Pure-Pursuit guided Cross-track error')
ax[1].grid()

ax[2].plot(log_t, log_delta)
ax[2].axhline(0.5, color = 'r', ls = ':')
ax[2].axhline(-0.5, color = 'r', ls = ':')
ax[2].set_xlabel('time (s)')
ax[2].set_ylabel('delta (rad)')
ax[2].set_title('Pure-Pursuit guided steering angle')
ax[2].grid()

ax[3].plot(log_t, log_velocity)
ax[3].axhline(0.5, color = 'r', ls = ':')
ax[3].set_xlabel('time (s)')
ax[3].set_ylabel('velocity (velocity)')
ax[3].set_title('PID-tuned angle')
ax[3].grid()

plt.tight_layout()
plt.show()
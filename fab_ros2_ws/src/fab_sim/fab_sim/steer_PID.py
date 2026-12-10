import numpy as np
import math as math
import mujoco.viewer
from fab_sim.reference_path import load_model_with_path, make_polyline_path
import time
import matplotlib.pyplot as plt
from fab_sim.oval_path import make_oval_path
import argparse

class steer_PID():
    def __init__(self, init_wypt_x, init_wypt_y, init_target_wypt_id = 0, Kp = 0, Ki = 0, Kd = 0):
        self.wypt_x = init_wypt_x
        self.wypt_y = init_wypt_y
        self.target_wypt_id = init_target_wypt_id
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.int_sig = 0.0
        self.prev_dist = np.Inf
        self.steer_prev_error = None
        self.max_steer = 0.5
        
    def find_target_point(self, car):
        
        nx, ny = self.wypt_x[-1], self.wypt_y[-1]
        self.prev_dist = np.Inf
            
        for i in range(self.target_wypt_id, len(self.wypt_x)):
            dx = self.wypt_x[i] - car.x
            dy = self.wypt_y[i] - car.y
            dist = np.hypot(dx, dy)
                
            if dist < self.prev_dist:
                self.target_wypt_id = i
                nx = self.wypt_x[i]
                ny = self.wypt_y[i]
                self.prev_dist = dist
            else:
                return nx, ny
        
        return nx, ny

    def next_state(self, car, dt):
        
        x_tp, y_tp = self.find_target_point(car)
        
        i = self.target_wypt_id
        
        if i < len(self.wypt_x) - 1:
            tx = self.wypt_x[i + 1] - self.wypt_x[i]
            ty = self.wypt_y[i + 1] - self.wypt_y[i]
        else:
            tx = self.wypt_x[i] - self.wypt_x[i - 1]
            ty = self.wypt_y[i] - self.wypt_y[i - 1]
        
        ex = car.x - x_tp
        ey = car.y - y_tp
        
        
        cte = (tx * ey - ty * ex) / np.hypot(tx, ty)
        P = self.Kp * cte
        self.int_sig += cte * dt
        I = self.Ki * self.int_sig
        
        if self.steer_prev_error is None:
            self.steer_derivative_part = 0.0
        else:
            self.steer_derivative_part = self.Kd * (cte - self.steer_prev_error) / dt
        
        self.steer_prev_error = cte
        
        steer_u_output = - (P + I + self.steer_derivative_part)
        
        steer_output = np.clip(steer_u_output, -self.max_steer, self.max_steer)
        return steer_output
        
        
                    


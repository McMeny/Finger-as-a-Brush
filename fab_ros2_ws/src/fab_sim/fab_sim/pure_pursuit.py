import numpy as np
import math as math
import mujoco.viewer
from fab_sim.reference_path import load_model_with_path, make_polyline_path
import time
import matplotlib.pyplot as plt
from fab_sim.oval_path import make_oval_path
import argparse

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

    

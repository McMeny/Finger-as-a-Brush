import numpy as np
import math as math
import mujoco.viewer
from fab_sim.reference_path import load_model_with_path, make_polyline_path
import time
import matplotlib.pyplot as plt
from fab_sim.oval_path import make_oval_path
import argparse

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
        
        if self.prev_error is None:
            derivative_part = 0.0
        else:
            derivative_part = self.Kd * (speed_error - self.prev_error) / dt 
        self.prev_error = speed_error
        
        u_output = prop_sig + integral_part + derivative_part
        return max(-1.0, min(1.0, u_output))

import numpy as np
import math as math
import mujoco.viewer
from fab_sim.reference_path import load_model_with_path, make_polyline_path
import time
import matplotlib.pyplot as plt
from fab_sim.oval_path import make_oval_path
import argparse

class lqr():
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
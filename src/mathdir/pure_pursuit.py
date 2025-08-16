#!/usr/bin/env python
# -- coding: utf-8 --

from scipy.spatial import distance 
from math import atan2
import numpy as np

WHEEL_BASE = 1.04
MAX_STEER = 2000
MIN_STEER = -2000

def get_steer(goal):

    e_ld = goal[1]
    ld = distance.euclidean(goal, [0, 0])
    sine_alpha = e_ld/ld
    steer = np.rad2deg(atan2(2 * WHEEL_BASE * sine_alpha, ld)) * 71
    # check steer constraints
    if steer > MAX_STEER:
        steer = MAX_STEER
    elif steer < MIN_STEER:
        steer = MIN_STEER
    return steer
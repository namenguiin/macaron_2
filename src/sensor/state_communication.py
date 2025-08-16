#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
Created on Thu Aug  6 18:07:41 2020
@author: JHP
"""
import rospy
import numpy as np
from geometry_msgs.msg import Pose
#from macaron_2.msg import Candidate_path
from std_msgs.msg import Float64MultiArray, Int32
import sys
sys.path.append("../")


class finite_state_communicationer :
    
    def __init__(self) :
        self.state_sub = rospy.Subscriber('behavior_state', Int32, self.__state_callback, queue_size = 1)
        self.state_val = 0
        self.state_flag = False

    def __state_callback(self,state):
        self.state_val = state.data
    def get_current_state(self):
        return self.state_val
    def readySensor(self):
        return self.state_flag
    def setSensorFlagOff(self):
        self.state_flag = False
    
def main() :
    print("hello world!")
    fsc = finite_state_communicationer()
    print(fsc.readySensor())
    
if __name__ == '__main__':
    main()

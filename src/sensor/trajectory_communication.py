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
from std_msgs.msg import Float64MultiArray
import sys
sys.path.append("../")


class trajectory_communicationer :
    
    def __init__(self) :
        self.goal_sub = rospy.Subscriber('next_goal', Pose, self.__goal_callback, queue_size = 1)
        self.kappa_sub = rospy.Subscriber('kappa', Float64MultiArray, self.__kappa_callback, queue_size = 1)
        self.goal_val = []
        self.kappa_val = []
        self.goal_flag = False
        self.kappa_flag = False

    def __goal_callback(self,goal):
        self.goal_val = [goal.position.x, goal.position.y]
        self.goal_flag = True
    def __kappa_callback(self,kappa):
        self.kappa_val = kappa.data
        self.kappa_flag = True

    def get_current_goal(self):
        return self.goal_val
    def get_current_kappa(self):
        return self.kappa_val
    def readySensor(self):
        return self.goal_flag & self.kappa_flag
    def setSensorFlagOff(self):
        self.goal_flag = False
        self.kappa_flag = False
    
def main() :
    print("hello world!")
    #print(fsc.readySensor())
    
if __name__ == '__main__':
    main()

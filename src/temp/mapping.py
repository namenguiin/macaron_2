#!/usr/bin/env python

import rospy
from geometry_msgs.msg import Pose
import numpy as np
import matplotlib.pyplot as plt
from scipy.spatial import distance
import sys
from time import sleep
index = 0
waypoint = np.empty((1,2))
dt=0.1
class Draw_map():
    def __init__(self):
        self.listen_xy = rospy.Subscriber('current_tm', Pose, self.listen_pose, queue_size=1)
        self.listen()
    def listen_pose(self, pose):
        # Receive pose
        global index, waypoint
        waypoint = np.append(waypoint, np.array([[pose.position.x, pose.position.y]]), axis=0)
        sleep(0.5)
        index += 1
        if index > 3: # 5 seconds after
            dst = distance.euclidean(waypoint[1], waypoint[-1])
            print(dst)
            if dst < 1.5:
                waypoint = np.delete(waypoint, (0), axis=0)
                print("Saved")
                np.save('/home/zzino/catkin_ws/src/macaron_2/path/parking', waypoint)
                np.savetxt('/home/zzino/catkin_ws/src/macaron_2/path/parking.txt', waypoint, fmt='%f', delimiter=',')
                self.interpolate_waypoint(waypoint)
                np.save('/home/cheon/catkin_ws/src/macaron_2/path/parking-2', sampled_path)
                np.savetxt('/home/cheon/catkin_ws/src/macaron_2/path/parking-2.txt', sampled_path, fmt='%f', delimiter=',')
                sys.exit()
                return -1

    def interpolate_waypoint(self, waypoint):
        # Interpolate the waypoints
        global sampled_path
        order = 3 # cubic spline
        trasposed_waypoint = np.transpose(waypoint)
        point_num = waypoint.shape[0]
        weight = 0.5 # curvature of spline curve
        weighted_point = np.zeros(trasposed_waypoint.shape)

        for x in range(1, point_num-1):
            weighted_point[0, x] = (1 - weight)*(trasposed_waypoint[0, x+1] - trasposed_waypoint[0, x-1])
        for y in range(1, point_num-1):
            weighted_point[1, y] = (1 - weight)*(trasposed_waypoint[1, y+1] - trasposed_waypoint[1, y-1])
        
        sample_num = int(1/dt)
        sampled_path = np.zeros((2, sample_num*(point_num - 1) + 1)) # 2 is x, y
        poly = np.zeros((order + 1, point_num, 2)) # 2 is x, y

        # maybe.. Hermite interpolation?
        for big_node in range(0, point_num-1):
            for i in range(0, 2):
                t = 0
                poly[0][big_node][i] = +2*trasposed_waypoint[i, big_node] -2*trasposed_waypoint[i, big_node+1] +1*weighted_point[i, big_node] +1*weighted_point[i, big_node+1]
                poly[1][big_node][i] = -3*trasposed_waypoint[i, big_node] +3*trasposed_waypoint[i, big_node+1] -2*weighted_point[i, big_node] -1*weighted_point[i, big_node+1]
                poly[2][big_node][i] =                                                                         +1*weighted_point[i, big_node]
                poly[3][big_node][i] = +1*trasposed_waypoint[i, big_node]
                for small_node in range(0, sample_num):
                    sampled_path[i][small_node + sample_num*big_node] = poly[0][big_node][i]*t*t*t + poly[1][big_node][i]*t*t + poly[2][big_node][i]*t + poly[3][big_node][i]
                    t = t+dt

        # Through the waypoints..
        sampled_path[0, sample_num*(point_num - 1)] = trasposed_waypoint[0, point_num-1]
        sampled_path[1, sample_num*(point_num - 1)] = trasposed_waypoint[1, point_num-1]
        
        sampled_path = np.transpose(sampled_path)
    
    def listen(self):
        rospy.spin()

def main():
    rospy.init_node('Mapping')
    try:
        Draw_map()

    except rospy.ROSInterruptException:
        pass

## start code
if __name__ == '__main__':
    main()

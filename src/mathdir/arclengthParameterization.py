#!/usr/bin/env python

import rospy
import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import quad
from scipy.spatial import distance
from math import acos, atan2

# base_sample_test = np.load(file='/home/zzino/catkin_ws/src/macaron_2/path/manhae_base_true_sample_for_test.npy')

def interpolate_waypoint(waypoint, dt): # dt interval between waypoints
    trasposed_waypoint = np.transpose(waypoint)
    point_num = waypoint.shape[0] - 1
    # Weighted
    order = 3 # cubic spline
    weight = 0.5 # curvature of spline curve
    weighted_point = np.zeros(trasposed_waypoint.shape)

    for x in range(1, point_num):
        weighted_point[0, x] = (1 - weight)*(trasposed_waypoint[0, x+1] - trasposed_waypoint[0, x-1])
    for y in range(1, point_num):
        weighted_point[1, y] = (1 - weight)*(trasposed_waypoint[1, y+1] - trasposed_waypoint[1, y-1])
        
    sample_num = int(1/dt) # Number of small_node
    sampled_path = np.zeros((2, sample_num*point_num + 1)) # 2 is x, y
    poly = np.zeros((order + 1, point_num, 2)) # 2 is x, y

    # interpolation
    for big_node in range(0, point_num): # from 0 to point_num-1, because number of interval is point_num-1. So big_node is 0 ~ 40.
        for i in range(0, 2):
            t = 0
            poly[0][big_node][i] = +2*trasposed_waypoint[i, big_node] -2*trasposed_waypoint[i, big_node+1] +1*weighted_point[i, big_node] +1*weighted_point[i, big_node+1]
            poly[1][big_node][i] = -3*trasposed_waypoint[i, big_node] +3*trasposed_waypoint[i, big_node+1] -2*weighted_point[i, big_node] -1*weighted_point[i, big_node+1]
            poly[2][big_node][i] =                                                                         +1*weighted_point[i, big_node]
            poly[3][big_node][i] = +1*trasposed_waypoint[i, big_node]
            for small_node in range(0, sample_num):
                sampled_path[i][small_node + sample_num*big_node] = poly[0][big_node][i]*t*t*t + poly[1][big_node][i]*t*t + poly[2][big_node][i]*t + poly[3][big_node][i]
                t = t+dt
    sampled_path = np.delete(sampled_path, (-1), axis=1)
    sampled_path = np.transpose(sampled_path)

    return sampled_path, poly, point_num


def get_arc_length(poly, point_num, dt):
    Fsum, F = 0, 0
    sample_num = int(1/dt)
    s = [] # whole arc length array

    for big_node in range(0, point_num):
        for small_node in range(0, sample_num): # small node is 10
            ft = lambda t: ((3*poly[0][big_node][1]*t*t + 2*poly[1][big_node][1]*t + poly[2][big_node][1])**2 +
                            (3*poly[0][big_node][0]*t*t + 2*poly[1][big_node][0]*t + poly[2][big_node][0])**2)**0.5 # 0:x, 1:y
            F, err = quad(ft, 0, float(small_node+1)/sample_num) # 0, 0.1, 0.2, 0.3 ...
            s.append(F+Fsum)
        Fsum += F
    s.insert(0, 0)
    return s

def get_t_parameter(sampled_path, dt, s, ds):
    m = int((max(s))/ds)
    sample_num = int(1/dt)
    # Get j sequence in waypoints
    j = 0
    t_param = []
    for i in range(1, m + 1):
        while s[j*sample_num] > i*ds or s[(j+1)*sample_num] <= i*ds:
            j += 1

        # Bisection method
        t_left = j*sample_num
        t_right = (j + 1)*sample_num
        t_mid = int((t_left + t_right)/2)
        delta_s = 5
        while abs(i*ds - s[t_mid]) > 0.01:
            t_mid = int((t_left + t_right)/2)
            delta_s = s[t_mid] - s[j*sample_num]
            if delta_s < i*ds - s[j*sample_num]: t_left = t_mid
            else: t_right = t_mid
        t_param.append(t_mid)

    return t_param

def get_theta(waypoint, sampled_point, dt):
    sample_num = int(1/dt)
    theta = []
    for i in range(1, waypoint.shape[0]-1):
        delta_y = (sampled_point[i*sample_num + 1, 1] - sampled_point[i*sample_num, 1]) / dt # forward difference
        delta_x = (sampled_point[i*sample_num + 1, 0] - sampled_point[i*sample_num, 0]) / dt
        theta.append(atan2(delta_y, delta_x))

        # print("sequence: %d" % i)
        # print("delta_y: %f" % delta_y)
        # print("delta_x: %f" % delta_x)
        # print("theta: %f" % atan2(delta_y, delta_x))
    # Get zero and final sequence
    delta_y0 = sampled_point[1, 1] - sampled_point[0, 1] / dt # forward difference
    delta_x0 = sampled_point[1, 0] - sampled_point[0, 0] / dt
    theta.insert(0, atan2(delta_y0, delta_x0))

    delta_y_final = sampled_point[-1, 1] - sampled_point[-2, 1] / dt # backward difference
    delta_x_final = sampled_point[-1, 0] - sampled_point[-2, 0] / dt
    theta.append(atan2(delta_y_final, delta_x_final))
    
    return theta

def get_kappa(waypoint, sampled_point, dt):
    sample_num = int(1/dt)
    kappa = []
    for i in range(1, waypoint.shape[0]-1):
        y_1deriv = (sampled_point[i*sample_num + 1, 1] - sampled_point[i*sample_num, 1]) / dt# forward difference
        x_1deriv = (sampled_point[i*sample_num + 1, 0] - sampled_point[i*sample_num, 0]) / dt
        y_2deriv = (sampled_point[i*sample_num + 1, 1] - 2*sampled_point[i*sample_num, 1] + sampled_point[i*sample_num - 1, 1]) / (dt**2)
        x_2deriv = (sampled_point[i*sample_num + 1, 0] - 2*sampled_point[i*sample_num, 0] + sampled_point[i*sample_num - 1, 0]) / (dt**2)

        kappa_ = (x_1deriv*y_2deriv - x_2deriv*y_1deriv) / ((x_1deriv**2 + y_1deriv**2)**1.5)
        kappa.append(kappa_)

    # Get zero and final sequence
    y_1deriv0 = (sampled_point[1, 1] - sampled_point[0, 1]) / dt # forward difference
    x_1deriv0 = (sampled_point[1, 0] - sampled_point[0, 0]) / dt
        
    y_2deriv0 = (sampled_point[2, 1] - 2*sampled_point[1, 1] + sampled_point[0, 1]) / (dt**2) # Use sequence 1 2nd derivative
    x_2deriv0 = (sampled_point[2, 0] - 2*sampled_point[1, 0] + sampled_point[0, 0]) / (dt**2)

    kappa_0 = (x_1deriv0*y_2deriv0 - x_2deriv0*y_1deriv0) / ((x_1deriv0**2 + y_1deriv0**2)**1.5)
    kappa.insert(0, kappa_0)

    y_1deriv_final = (sampled_point[-1, 1] - sampled_point[-2, 1]) / dt # backward difference
    x_1deriv_final = (sampled_point[-1, 0] - sampled_point[-2, 0]) / dt
                                                               
    y_2deriv_final = (sampled_point[-3, 1] - 2*sampled_point[-2, 1] + sampled_point[-1, 1]) / (dt**2) # Use sequence -2 2nd derivative
    x_2deriv_final = (sampled_point[-3, 0] - 2*sampled_point[-2, 0] + sampled_point[-1, 0]) / (dt**2)

    kappa_final = (x_1deriv_final*y_2deriv_final - x_2deriv_final*y_1deriv_final) / ((x_1deriv_final**2 + y_1deriv_final**2)**1.5)
    kappa.append(kappa_final)

    return kappa


def main():
    rospy.init_node('arclengthParameterization')
    
    # global base_sample_test
    # waypoint = np.load(file='/home/zzino/catkin_ws/src/macaron_2/path/K-CITY-garage.npy')
    # dt = 0.01
    
    # sampled_path, poly, point_num = interpolate_waypoint(waypoint, dt)
    # s = get_arc_length(poly, point_num, dt)
    # t_param = get_t_parameter(sampled_path, dt, s, 1)

    # # Get base_frame
    # base_frame = np.empty((1, 2))
    # for i in range(0, len(t_param)):
    #     base_frame = np.append(base_frame, np.array([[sampled_path[t_param[i], 0], sampled_path[t_param[i], 1]]]), axis=0)
    # base_frame = np.delete(base_frame, (0), axis=0)
    
    # base_sample, base_poly, base_point_num = interpolate_waypoint(base_frame, dt)
    # theta = get_theta(base_frame, base_sample, dt)
    # kappa = get_kappa(base_frame, base_sample, dt)
    # # ####################################################### for s test ##############
    # # np.save('/home/han/catkin_ws/src/macaron_2/path/manhae_base_sample_for_test', base_frame)
    # # np.savetxt('/home/han/catkin_ws/src/macaron_2/path/manhae_base_sample_for_test.txt', base_frame, fmt='%f', delimiter=',')
    # ###################################################### for s test #################


    # base_frame = np.transpose(base_frame)
    # base_frame = np.array([base_frame[0], base_frame[1], theta, kappa])



    # # plt.plot(base_frame[0, :], base_frame[1, :], 'o',)
    # # plt.plot(range(0, 115), kappa, 'ro')
    # # plt.show() 
    
    

    # base_frame = np.transpose(base_frame)

    
    # #for s test
    # ##########################################################################################################################3###
    # # waypoint = np.load(file='/home/zzino/catkin_ws/src/macaron_2/path/manhae_base_sample_for_test.npy')
    # # dt = 0.1
    # # base_sample, poly, point_num = interpolate_waypoint(waypoint,dt)
    # # np.save('/home/zzino/catkin_ws/src/macaron_2/path/manhae_base_true_sample_for_test', base_sample)
    # # np.savetxt('/home/zzino/catkin_ws/src/macaron_2/path/manhae_base_true_sample_for_test.txt', base_sample, fmt='%f', delimiter=',')



    # #  np.save('/home/zzino/catkin_ws/src/macaron_2/path/manhae_base_sample', base_sample)
    # #  np.savetxt('/home/zzino/catkin_ws/src/macaron_2/path/manhae_base_sample.txt', base_sample, fmt='%f', delimiter=',')
    # ###############################################################################################################################
    # # np.save('/home/han/catkin_ws/src/macaron_2/path/K-CITY-2019-0.1m', base_frame)
    # # np.savetxt('/home/han/catkin_ws/src/macaron_2/path/K-CITY-2019-0.1m.txt', base_frame, fmt='%f', delimiter=',')
    
    
    # # plt.plot(base_frame[:, 0], base_frame[:, 1], 'o')
    # # # plt.plot(range(0, 115), kappa, 'ro')
    # # plt.show() 

## start code
if __name__ == '__main__':
    main()
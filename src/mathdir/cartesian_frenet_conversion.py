#!/usr/bin/env python
#-*-coding:utf-8-*-
"""
Created on Thu Aug  6 16:58:05 2020

@author: Elitebook 8570w
"""
import numpy as np
from math import sin, cos, tan, copysign, sqrt

class CartesianFrenetConverter :
    
    def cartesian_to_frenet(self,rs,rx,ry,rtheta,rkappa,rdkappa,x,y,v,a,theta,kappa):
        dx = x - rx
        dy = y - ry
        d, d_d, d_dd, s, s_d, s_dd = 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        cos_theta_r = cos(rtheta)
        sin_theta_r = sin(rtheta)
        
        cross_rn_nd = cos_theta_r * dy - sin_theta_r * dx
        d = copysign(sqrt(dx*dx+dy*dy),cross_rn_nd)
        
        delta_theta = theta - rtheta
        tan_delta_theta = tan(delta_theta)
        cos_delta_theta = cos(delta_theta)
        
        one_minus_kappa_r_d = 1 - rkappa * d
        d_d = one_minus_kappa_r_d * tan_delta_theta
        
        kappa_r_d_prime = rdkappa * d + rkappa * d_d
        d_dd = -1.0 * kappa_r_d_prime * tan_delta_theta + one_minus_kappa_r_d / cos_delta_theta / cos_delta_theta * (kappa * one_minus_kappa_r_d/ cos_delta_theta - rkappa)
        
        s = rs
        
        s_d = v * cos_delta_theta/ one_minus_kappa_r_d
        delta_theta_prime = one_minus_kappa_r_d / cos_delta_theta * kappa - rkappa
        
        s_dd = (a * cos_delta_theta - s_d * s_d * 
                (d_d * delta_theta_prime - kappa_r_d_prime))/one_minus_kappa_r_d
        
        return d, d_d, d_dd, s, s_d, s_dd

    def cartesian_to_frenet_only_d(self,rs,rx,ry,rtheta,rkappa,rdkappa,x,y,theta,kappa):
        dx = x - rx
        dy = y - ry
        d, d_d, d_dd = 0.0, 0.0, 0.0
        cos_theta_r = cos(rtheta)
        sin_theta_r = sin(rtheta)
        
        cross_rn_nd = cos_theta_r * dy - sin_theta_r * dx
        d = copysign(sqrt(dx*dx+dy*dy),cross_rn_nd)
        
        delta_theta = theta - rtheta
        tan_delta_theta = tan(delta_theta)
        cos_delta_theta = cos(delta_theta)
        
        one_minus_kappa_r_d = 1 - rkappa * d
        d_d = one_minus_kappa_r_d * tan_delta_theta
        
        kappa_r_d_prime = rdkappa * d + rkappa * d_d
        d_dd = -1.0 * kappa_r_d_prime * tan_delta_theta + one_minus_kappa_r_d / cos_delta_theta / cos_delta_theta * (kappa * one_minus_kappa_r_d/ cos_delta_theta - rkappa)
                
        return d, d_d, d_dd
    
    
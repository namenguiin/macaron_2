#!/usr/bin/env python
import rospy
import roslib
from math import cos, sin, pi, atan2
from std_msgs.msg import Float64,Int16
from macaron_2.msg import Vel_ld, erp42_read # Topic Vel_ld have ( vel / ld / brake )
from time import sleep
import time
# waypoint = np.load(file='/home/han/catkin_ws/src/macaron_2/path/manhae1.npy')
# sampled_path = np.load(file='/home/han/catkin_ws/src/macaron_2/path/manhae2.npy')
# arcleng_path = np.load(file= '/home/han/catkin_ws/src/macaron_2/path/manhae_arclength.npy')
x_offset = 955789
y_offset = 1951239
ld =  0
_brake = 1
steer = 0
gear =0x001
vel = 0
v_max = 60 
vel_ld = Vel_ld()
class _Getch:
    """Gets a single character from standard input.  Does not echo to the screen."""
    def __init__(self):
        try:
            self.impl = _GetchWindows()
        except ImportError:
            self.impl = _GetchUnix()

    def __call__(self): return self.impl()


class _GetchUnix:
    def __init__(self):
        import tty, sys

    def __call__(self):
        import sys, tty, termios
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(sys.stdin.fileno())
            ch = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        return ch


class _GetchWindows:

    def __init__(self):
        import msvcrt

    def __call__(self):
        import msvcrt
        return msvcrt.getch()



class Vel_Planner:
    def __init__(self): 
        self.path_planner_pub_ld = rospy.Publisher('vel_ld',Vel_ld,queue_size=1)
        
        self.run()
    def plan_vel(self):
        global vel, ld , steer, _brake, vel_ld, gear
        self.key_press()

        vel_ld.speed = vel
        vel_ld.brake = _brake #by mission
        vel_ld.ld = ld
        vel_ld.steer = steer
        vel_ld.gear = gear
        
        print(vel_ld)
        self.path_planner_pub_ld.publish(vel_ld)    

    def key_press(self):
        global vel, _brake, steer, gear
        getch = _Getch()
        print("press w/s/a/d/,/./g/e")
        input_value = getch() 
        if input_value == 'w' : #go up
            if gear ==0x00:
                vel = vel +5
            else:
                vel =vel -5
                if vel <0:
                    gear = 0x00
            if vel >v_max :
                vel=v_max           
        elif input_value=='s': #go down
            if gear ==0x00:
                vel= vel-5
            else:
                vel=vel+5
                if vel > v_max:
                    vel = v_max
            if vel < 0 :
                vel = 0
                gear = 0x02

        elif input_value=='a':  # left
            steer = steer + 100
            if steer >2000:
                steer=2000
        elif input_value=='d':  # right
            steer = steer - 100
            if steer < -2000:
                steer = -2000            
        elif input_value==',':  # break up
            _brake = _brake +5
            if _brake >200:
                _brake= 200
        elif input_value=='.':  # break down
            _brake = _brake -5
            if _brake < 1 :
                _brake= 1       
        elif input_value=='g': #change gear forward / backward
            if gear==0x00:
                gear=0x02
            else:
                gear=0x00
        elif input_value=='e':  # e-stop
            steer =0
            vel =0
            _brake = 1
            for i in range(1,100):  
                
                sleep(0.025)    
                _brake = _brake + 1
                vel_ld.speed = vel
                vel_ld.brake = _brake #by mission
                vel_ld.ld = ld
                vel_ld.steer = steer
                vel_ld.gear = gear
                print(vel_ld)
                self.path_planner_pub_ld.publish(vel_ld)
            if _brake == 100:
                _brake=0
        
                # vel_pid = vel + int (pid)
    def run(self):
        rate=rospy.Rate(50)
        while not rospy.is_shutdown():
            self.plan_vel()
            rate.sleep()

def main():
    rospy.init_node('vel_planner', anonymous=True)
    Vel_Planner() 


## start code   
if __name__ == '__main__':
    main()

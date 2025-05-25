from TMMC_Wrapper import *
import rclpy
import numpy as np
import math
import time
from ultralytics import YOLO

# Variable for controlling which level of the challenge to test -- set to 0 for pure keyboard control
challengeLevel = 2

# Set to True if you want to run the simulation, False if you want to run on the real robot
is_SIM = False

# Set to True if you want to run in debug mode with extra print statements, False otherwise
Debug = False

# Initialization    
if not "robot" in globals():
    robot = Robot(IS_SIM=is_SIM, DEBUG=Debug)
    
control = Control(robot)
camera = Camera(robot)
imu = IMU(robot)
logging = Logging(robot)
lidar = Lidar(robot)

if challengeLevel <= 2:
    control.start_keyboard_control()
    rclpy.spin_once(robot, timeout_sec=0.1)
def collision_detection():
    myscan = lidar.checkScan()
    lidardatafront = lidar.detect_obstacle_in_cone(myscan, 0.6, 0, 30)
    if lidardatafront[0] != -1:
        print(lidardatafront)
        if lidardatafront[0] > 0.3:
            return 1
        else:
            return 2
        
    else:
        return 0
def collision_action():
    if collision_detection() == 1:
        control.set_cmd_vel(0, 0.0, 0.3)
        time.sleep(0.4)
    elif collision_detection() == 2:
        control.set_cmd_vel(-1.0, 0.0, 0.3)
        time.sleep(0.3)

def course_correction():
    myscan = lidar.checkScan()
    lidardatafront = lidar.detect_obstacle_in_cone(myscan, 0.6, 0, 30)
    if lidardatafront[0] != -1:
        print(lidardatafront)
        if lidardatafront[0] > 0.3:
            control.set_cmd_vel(0, 0.0, 0.3)
            time.sleep(0.4)
        else:
            control.set_cmd_vel(-1.0, 0.0, 0.3)
            time.sleep(0.3)
        if abs(lidardatafront[1]) > 5:
            if lidardatafront[1] > 0:
                control.rotate(5, 1)
                #turn left 5 degrees
            else:
                control.rotate(5, -1)
                #turn right 5 degrees

def stop_sign_detection():
    img = camera.rosImg_to_cv2()
    stop_sign_detected = camera.ML_predict_stop_sign(img)
    detected = stop_sign_detected[0]
    return detected
seen_stop = False
def stop_sign_action():
    global seen_stop
    if stop_sign_detection():
        seen_stop = True

    if seen_stop and not stop_sign_detection():
        print("stopping")
        control.set_cmd_vel(0.0, 0.0, 3)
        time.sleep(3)
        seen_stop = False
try:
    if challengeLevel == 0:
        while rclpy.ok():
            rclpy.spin_once(robot, timeout_sec=3)
            time.sleep(0.1)
            # Challenge 0 is pure keyboard control, you do not need to change this it is just for your own testing

    if challengeLevel == 1:
        while rclpy.ok():
            rclpy.spin_once(robot, timeout_sec=0.1)
            time.sleep(0.1)
            # Write your solution here for challenge level 1
            # It is recommended you use functions for aspects of the challenge that will be resused in later challenges
            # For example, create a function that will detect if the robot is too close to a wall

            collision_action()
            

    if challengeLevel == 2:
        while rclpy.ok():
            rclpy.spin_once(robot, timeout_sec=0.1)
            time.sleep(0.1)
            # Write your solution here for challenge level 2
            stop_sign_action()

            
    if challengeLevel == 3:
        while rclpy.ok():
            rclpy.spin_once(robot, timeout_sec=0.1)
            time.sleep(0.1)
            # Write your solution here for challenge level 3 (or 3.5)

    if challengeLevel == 4:
        while rclpy.ok():
            rclpy.spin_once(robot, timeout_sec=0.1)
            time.sleep(0.1)
            # Write your solution here for challenge level 4

    if challengeLevel == 5:
        while rclpy.ok():
            rclpy.spin_once(robot, timeout_sec=0.1)
            time.sleep(0.1)
            # Write your solution here for challenge level 5
            

except KeyboardInterrupt:
    print("Keyboard interrupt received. Stopping...")

finally:
    control.stop_keyboard_control()
    robot.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

from TMMC_Wrapper import *
import rclpy
import numpy as np
import math
import time
from ultralytics import YOLO

# Variable for controlling which level of the challenge to test -- set to 0 for pure keyboard control
challengeLevel = 2

# Set to True if you want to run the simulation, False if you want to run on the real robot
is_SIM = True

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

def lidar_test():
    lidar_data = lidar.checkScan()
    distance = lidar.detect_obstacle_in_cone(lidar_data, 0.5, 0, 50)
    print(str(distance))

def imu_test():
    imu_data = imu.checkImu().orientation
    angle = imu.rotation_angle(imu_data)
    print(str(angle))

def camera_test():
    camera.checkImageRelease()

def stop_sign_detection():
    img = camera.rosImg_to_cv2()
    stop_sign_detected = camera.ML_predict_stop_sign(img)
    detected = stop_sign_detected[0]
    x_diff = stop_sign_detected[3] - stop_sign_detected[1]
    y_diff = stop_sign_detected[4] - stop_sign_detected[2]
    return detected, x_diff, y_diff

def april_tag_detection():
    img = camera.rosImg_to_cv2()
    april_tags = camera.estimate_apriltag_pose(img)
    if not april_tags:
        print("No april tags :(")
        return
    elif len(april_tags) > 1:
        print(f"{len(april_tags)} april tags :(")
        return 
    else:
        print("tag found")
        return april_tags[0]

def trial():
    turns = [(90, 1), (45, 1), (135, 1)]
    turn_index = 0

    speed = 2
    turnspeed = 1
    
    while rclpy.ok():
        lidar_data = lidar.checkScan()
        distance = lidar.detect_obstacle_in_cone(lidar_data, 0.5, 0, 20)[0]
        
        tag_info = april_tag_detection()
        if tag_info:
            tag_dist = tag_info[1]
            tag_angle = tag_info[2]            
        else:
            tag_dist = None
            tag_angle = None
        print(f"distance: {distance}")
        if distance < 0.5 and distance != -1:
            # Assuming can see tag
            print("wall collision")
            if tag_angle is not None:
                # next action
                print("do next action correct")
                control.rotate(turns[turn_index])
                turn_index += 1

            else:
                # adjust angle - wall collision
                print("lidar correct")
                while not tag_info:
                    control.set_cmd_vel(0, turnspeed)
                    tag_info = april_tag_detection()
                print("move towards tag")
                control.set_cmd_vel(speed, 0, 2)
            
            # Assuming can't see tag
            # next action
            # print("do next action correct")
            # control.rotate(turns[turn_index][0], turns[turn_index][1])
            # turn_index += 1
        else:
            
            if tag_angle is not None:
                if tag_angle > 0:
                    rotate_dir = -1
                else:
                    rotate_dir = 1
                tag_angle = abs(tag_angle) / 1# offset bc otherwise correction too large
                control.rotate(tag_angle, rotate_dir)
                print(f"turn to tag: {tag_angle}, {rotate_dir}")
            else:
                print("can't see tag")
            # Move forward
            print("move towards tag")
            control.set_cmd_vel(speed, 0, 2)
        print("sleep")
        time.sleep(0.5)

def logging_test(): 
    pass

try:
    if challengeLevel == 0:
        while rclpy.ok():
            rclpy.spin_once(robot, timeout_sec=0.1)
            time.sleep(0.1)
            # Challenge 0 is pure keyboard control, you do not need to change this it is just for your own testing

    if challengeLevel == 1:
        # while rclpy.ok():
        #     rclpy.spin_once(robot, timeout_sec=0.1)
            # time.sleep(0.1)
        # input()
        # time.sleep(2)
        # control.rotate(90, 1)
        # time.sleep(2)
        # control.rotate(90, -1)
        #     # Write your solution here for challenge level 1
        #     # It is recommended you use functions for aspects of the challenge that will be resused in later challenges
        #     # For example, create a function that will detect if the robot is too close to a wall
            
        #     # print(stop_sign_detection())
        #     # camera.checkImageRelease()
            
        #     # STOP SIGN TEST
            # camera_test()
            # print("img printed!")
            # print(stop_sign_detection)
            # print(april_tag_detection)
            # time.sleep(1)
            # if stop_sign_detection()[0]:
            #     control.set_cmd_vel(0, 0, 3)
            # tag_info = april_tag_detection()
            # if tag_info:
            #     tag_dist = april_tag_detection()[1]
            #     tag_angle = april_tag_detection()[2]
            # if tag_angle is not None:
            #     control.rotate(tag_angle, 1)
            #     control.set_cmd_vel(0.5,0.5)
            # print(tag_info)
        #     else:
        #         print("Error: no tag angle")
            
        #     # print("start")
        #     # control.set_cmd_vel(2, 0, 1)
        #     # time.sleep(0.3)
        #     # print("end")
        input("Waiting for input:")
        print("start trial !")    
        trial()  


    if challengeLevel == 2:
        while rclpy.ok():
            camera_test()
            print(stop_sign_detection)
            time.sleep(1)
            # if stop_sign_detection()[0]:
            #     control.set_cmd_vel(0, 0, 3)
            # time.sleep(0.1)

            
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

from TMMC_Wrapper import *
import rclpy
import numpy as np
import math
import time
from ultralytics import YOLO

# Variable for controlling which level of the challenge to test -- set to 0 for pure keyboard control
challengeLevel = 3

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
    # stop_sign_x_mid = stop_sign_detected[3] - stop_sign_detected[1]
    # stop_sign_y_mid = stop_sign_detected[4] - stop_sign_detected[2]
    return detected

# def stop_sign_placement():
#     img = camera.rosImg_to_cv2()
#     stop_sign_detected = camera.ML_predict_stop_sign(img)
#     detected = stop_sign_detected[0]
#     return detected

seen_stop = False
stopped = False
def stop_sign_action():
    global seen_stop
    global stopped
    
    if stop_sign_detection():
        seen_stop = True
        print("seen stop")
    if seen_stop and not stop_sign_detection() and not stopped:
        print("stopping")
        control.set_cmd_vel(0.0, 0.0, 3)
        time.sleep(3)
        seen_stop = False
        stopped = True
        return True
    return False


def april_tag_detection():
    img = camera.rosImg_to_cv2()
    april_tags = camera.estimate_apriltag_pose(img)
    if not april_tags:
        # print("No april tags :(")
        return
    elif len(april_tags) > 1:
        # print(f"{len(april_tags)} april tags :(")
        return 
    else:
        # print("tag found")
        return april_tags[0]

def turn_find_tag(turnspeed: float, turn_boundary: int):
    imu_data = imu.checkImu().orientation
    start_angle = rad_to_deg(imu.rotation_angle(imu_data))
    # print(f"start angle: {start_angle}")
    boundary_angle = turn_boundary
    tag_info = april_tag_detection()
    multiplier = 1

    # i = 0
    while not tag_info:
        imu_data = imu.checkImu().orientation
        angle = rad_to_deg(imu.rotation_angle(imu_data)) - start_angle
        if angle > boundary_angle:
            if multiplier == 1:
                multiplier = -1
            else:
                print("tag not found")
                return None
        
        
        # if i > 50:
        #     print(f"angle:{angle}")
        #     print(f"imu rotation angle:{rad_to_deg(imu.rotation_angle(imu_data))}")
        #     i = 0
        # i += 1
        control.send_cmd_vel(0.0, turnspeed * multiplier)
        tag_info = april_tag_detection()
    print("tag found")
    return tag_info

def turn_to_tag(turnspeed: float, angle: float, angle_correction: float) -> None:
    if angle > 0:
        rotate_dir = -1
    else:
        rotate_dir = 1
    angle = abs(angle) * angle_correction# offset bc otherwise correction too large
    control.rotate(angle, rotate_dir, turnspeed)

def rad_to_deg(angle: float):
    return angle * 180 / math.pi

def auton_no_correct():
    turns = [(90, 1), (45, 1), (135, 1)]
    # first should be 0.3 though
    distances = [0.3, 0.8, 0.5, 0.5]
    turn_index = 0

    speed_correction = 0.25 # set at 1 for real run, just corrects speed to be lower in simulation
    angle_correction = 0.2 # et at 1 for real run, just corrects angle adjustment to be lower in simulation

    speed = 1 * speed_correction
    turnspeed = 1 * speed_correction
    move_time = 0.5

    while rclpy.ok():
        lidar_data = lidar.checkScan()
        distance = lidar.detect_obstacle_in_cone(lidar_data, 0.5, 0, 15)[0]
        tag_info = april_tag_detection()
        if tag_info:
            tag_dist = tag_info[1]
            tag_angle = tag_info[2]            
        else:
            tag_dist = None
            tag_angle = None

        print(f"distance: {distance}")

        if distance < distances[turn_index] and distance != -1:
            
            control.rotate(turns[turn_index][0], turns[turn_index][1], turnspeed)
            
            turn_index += 1
        else:
            print("move forward")
            control.send_cmd_vel(speed, 0.0)
            # control.set_cmd_vel(speed, 0.0, move_time)
        print(f"turn_index: {turn_index}")


def auton_half_correct():
    turns = [(80, 1), (50, 1), (108, 1)]
    # first should be 0.3 though
    distances = [0.7, 0.7, 0.5, 0.5]
    turn_index = 0

    speed_correction = 0.8 # 0.25 # set at 1 for real run, just corrects speed to be lower in simulation
    angle_correction = 0.1# 0.3 # et at 1 for real run, just corrects angle adjustment to be lower in simulation

    speed = 1 * speed_correction
    turnspeed = 1 * speed_correction
    move_time = 0.4
    move_stop_time = 3

    adjust_count = 0

    while rclpy.ok():
        lidar_data = lidar.checkScan()
        distance = lidar.detect_obstacle_in_cone(lidar_data, 0.9, 0, 5)[0]
        tag_info = april_tag_detection()
        if tag_info:
            tag_dist = tag_info[1]
            tag_angle = tag_info[2]            
        else:
            tag_dist = None
            tag_angle = None
        if turn_index == 1:
            print("course corrected")
            course_correction()
        if tag_angle and turn_index > 0:
            print(f"turn to tag: {tag_angle * angle_correction}")
            if turn_index == 1 and adjust_count < 2:
                tag_angle += 12
                adjust_count += 1
                print(f"angle adjusted: {tag_angle}")
            # if adjust_count == 2:
            #     turn_index += 1
            #     control.rotate(turns[turn_index][0], turns[turn_index][1], turnspeed)
            #     time.sleep(1)
            #     print("turn to find 2")
            #     tag_angle = turn_find_tag(turnspeed * 0.5, 45)[2]
            #     turn_to_tag(turnspeed, tag_angle, angle_correction)
            #     adjust_count += 1
            if abs(tag_angle) < 2:
                print("found tag but no adjustments needed")
            else:
                # pass # during testing, can't see tag when too close
                
                turn_to_tag(turnspeed, tag_angle, angle_correction)
        else:
            # adjust angle - wall collision
            # print("find tag")
            # lidar move back method
            pass # during testing, can't see tag when too close

        print(f"distance: {distance}")
        # if turn_index == 1:
        #     if stop_sign_action():
        #         print("rotate a lil bit")
        #         control.rotate(5, -1, turnspeed)
        #         control.set_cmd_vel(speed, 0.0, 0.5)
        #         print("find angle")
        #         tag_angle = turn_find_tag(turnspeed * 0.5, 60)[2]
        #         turn_to_tag(turnspeed, tag_angle, angle_correction)
        if turn_index < 3:
            if distance < distances[turn_index] and distance != -1:
                control.set_cmd_vel(-0.5, 0.0, 0.1)
                # if not tag_angle:
                    # print("do small turn")
                    # # control.rotate(turns[turn_index][0], turns[turn_index][1], turnspeed)
                    # tag_angle = turn_find_tag(turnspeed)[2]
                    # turn_to_tag(turnspeed, tag_angle, angle_correction)
                # else:
                print(f"do big turn {turns[turn_index][0]}")
                control.rotate(turns[turn_index][0], turns[turn_index][1], turnspeed)
                time.sleep(2)
                turn_index += 1
                if turn_index == 1:
                    control.set_cmd_vel(speed, 0.0, move_stop_time)
                    time.sleep(2)
                    print("turn to find 1")
                    tag_angle = turn_find_tag(turnspeed * 0.5, 45)[2]
                    if turn_index == 1:
                        tag_angle += 12
                        print(f"angle adjusted: {tag_angle}")
                    turn_to_tag(turnspeed, tag_angle, angle_correction)
                elif turn_index == 2:
                    print("turn to find 2")
                    tag_angle = turn_find_tag(turnspeed * 0.5, 45)[2]
                    turn_to_tag(turnspeed, tag_angle, angle_correction)
            else:
                print("move forward")
                control.send_cmd_vel(speed, 0.0)
                # control.set_cmd_vel(speed, 0.0, move_time)
            # print("sleep")
        else:
            print("move forward course correction")
            control.send_cmd_vel(speed, 0.0)
            course_correction()
        print(f"turn_index: {turn_index}")
        # camera_test()
        time.sleep(0.1)

def course_correction():
    myscan = lidar.checkScan()
    lidardatafront = lidar.detect_obstacle_in_cone(myscan, 0.4, 0, 30)
    if lidardatafront[0] != -1:
        print(lidardatafront)
        if lidardatafront[0] > 0.3:
            print("stop")
            control.set_cmd_vel(0, 0.0, 0.3)
            time.sleep(0.4)
        else:
            print("backing up")
            control.set_cmd_vel(-1.0, 0.0, 0.3)
            time.sleep(0.3)
        if abs(lidardatafront[1]) > 5:
            if lidardatafront[1] > 0:
                print("turn right")
                control.rotate(2, -1, 0.5)
                #turn left 5 degrees
            else:
                control.rotate(2, 1, 0.5)
                print("turn left")
                #turn right 5 degrees

def auton_correct():
    id_to_distance = {7: 0.4, 3: 0.7, 5: 0.5, 6: 0.5}
    turns = [(90, 1), (45, 1), (135, 1)]
    turn_index = 0
    big_turn_cooldown = 0
    distances = [0.4, 0.8, 0.7, 0.5]
    speed_correction = 0.25 # set at 1 for real run, just corrects speed to be lower in simulation
    angle_correction = 0.3 # et at 1 for real run, just corrects angle adjustment to be lower in simulation

    speed = 1 * speed_correction
    turnspeed = 1 * speed_correction
    move_time = 1 
    stop_move_time = 6
    
    while rclpy.ok():
        lidar_data = lidar.checkScan()
        distance = lidar.detect_obstacle_in_cone(lidar_data, 0.9, 0, 20)[0]
        
        tag_info = april_tag_detection()
        if tag_info:
            tag_id = tag_info[0]
            tag_dist = tag_info[1]
            tag_angle = tag_info[2]            
        else:
            tag_dist = None
            tag_angle = None
        print(f"distance: {distance}")


        if tag_info:
            print(f"id:{tag_id}")
            
            upper_bound = id_to_distance[tag_id] + 0.1
            lower_bound = id_to_distance[tag_id] - 0.1

            print(f"upper:{upper_bound}")
            print(f"lower:{lower_bound}")
            if lower_bound < tag_dist < upper_bound:
                print("turn to next location")
                tag_angle = turn_find_tag(turnspeed)[2]
                turn_to_tag(turnspeed, tag_angle, angle_correction)
                turn_index += 1

        if tag_angle:
            print(f"turn to tag: {tag_angle}")
            if abs(tag_angle) < 2:
                print("found tag but no adjustments needed")
            else:
                # pass # during testing, can't see tag when too close
                turn_to_tag(turnspeed, tag_angle, angle_correction)
        else:
            # adjust angle - wall collision
            # print("find tag")
            # lidar move back method
            pass # during testing, can't see tag when too close

            # turn_info = turn_find_tag(turnspeed)
            # if turn_info:
            #     tag_angle = turn_info[2]
            #     if abs(tag_angle) < 2:
            #         print("found tag but no adjustments needed")
            #     else:
            #         print("turn to tag")
            #         turn_to_tag(turnspeed, tag_angle, angle_correction)

        if distance < 0.5 and distance != -1: #and big_turn_cooldown > 2:
            
            # control.rotate(turns[turn_index][0], turns[turn_index][1], turnspeed)
            # turn_index += 1
            # if turn_index == 0:
            #     print("go to stop sign")
            #     tag_angle = turn_find_tag(turnspeed)[2]
            #     turn_to_tag(turnspeed, tag_angle, angle_correction)
            #     turn_index += 1
            #     control.set_cmd_vel(speed, 0.0, stop_move_time)
            #     time.sleep(3)
            # else:
            print("adjust turn")
            tag_angle = turn_find_tag(turnspeed)[2]
            turn_to_tag(turnspeed, tag_angle, angle_correction)
            turn_index += 1
            # big_turn_cooldown = 0
        else:
            print("move forward")
            control.set_cmd_vel(speed, 0.0, move_time)
            # big_turn_cooldown += 1
        print("sleep")
        time.sleep(0.1)


def logging_test(): 
    pass

try:
    if challengeLevel == 0:
        while rclpy.ok():
            rclpy.spin_once(robot, timeout_sec=0.1)
            time.sleep(0.1)
            # Challenge 0 is pure keyboard control, you do not need to change this it is just for your own testing

    if challengeLevel == 1:
        i = 0
        while rclpy.ok():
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
            camera_test()
            print("img printed!")
            print(stop_sign_detection)
            # print(april_tag_detection)
            time.sleep(1)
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
            # imu_data = imu.checkImu().orientation
            # angle = imu.rotation_angle(imu_data)
            # print(f"angle:{angle}, {i}")
            # i += 1
            # time.sleep(1)

    if challengeLevel == 2:
        while rclpy.ok():
            # stop_sign_action()
            print("camera test!")
            # camera_test()
            
            img = camera.rosImg_to_cv2()
            print("image got")
            stop_sign_detected = camera.ML_predict_stop_sign(img)
            print("stop sign detection done")
            # print(stop_sign_detection())
            print(stop_sign_detected)
            time.sleep(1)
            # april_tag = april_tag_detection()
            # if april_tag:

            #     print(f"id:{april_tag[0]}")
            # time.sleep(1)
            # if stop_sign_detection()[0]:
            #     control.set_cmd_vel(0, 0, 3)
            # time.sleep(0.1)

            
    if challengeLevel == 3:
        # while rclpy.ok():
        #     rclpy.spin_once(robot, timeout_sec=0.1)
        #     time.sleep(0.1)
            # Write your solution here for challenge level 3 (or 3.5)
        input("Waiting for input:")
        print("start trial !")
        auton_half_correct()  
        

    if challengeLevel == 4:
        input("Waiting for input:")
        print("start trial !")
        while rclpy.ok():
            rclpy.spin_once(robot, timeout_sec=0.1)
            time.sleep(0.1)
            control.send_cmd_vel(0.8, 0.0)

            course_correction()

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

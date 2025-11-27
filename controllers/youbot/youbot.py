#
# The Youbot robot is expected to approach the table, inspect it, and drop as many cubes as
# possible into the bin. You can drop each cube one by one using the front arm of the robot or,
# alternatively, you can try to drop multiple cubes into the bin with a single trip using the tray
# that the robot has on its second arm. If you use the tray, you can tilt the tray So that the
# cubes fall into the bin, or drop each of them one by one using the gripper (feel free to make
# your own choice).
#
# The code provided already gives you access to all the sensors of the robots: a 2D LiDAR (Hokuyo
# UTM-30LX), a GPS, an RGB camera, a depth camera, a compass, an accelerometer, a gyro, the four
# motors of the wheels and their corresponding position sensors, and the joints of the two arms.
# You can either try to use fewer sensors and have a moderate performance, you can use more or all
# of them and aim for better performance, or something in between (your choice!).
# 
# If you don't feel too confident, a good starting point would be making the robot go to the table
# and then to the bin. Once you get that done, you can start thinking about grabbing the cubes.
# Before starting writing code, make sure you think about the STRATEGY you want to follow to solve
# the mission, the sensors you will use, and how you are going to coordinate the behaviours.
#
# For your peace of mind: You don't necessarily need to be able to drop all cubes into the bin to
# get a pass mark.

# Tips for extra performance:
# - The robot drops all cubes into the bin.
# - The robot actively explores the table to find cubes instead of assuming a specific initial position.
# - If a cube is accidentally dropped, the robot is aware and recovers from the error.
#

import math

import numpy as np

import cv2
import kinpy as kp



from youbot_base import YouBot


def main():
    robot = YouBot()
    
    # Youbot has an omnidirectional base, an arm with a tray, and an arm with gripper/camera
    # here are some exemplary commands
    
    # ARMS
    # Similar functions available as in the tutorial with the UR5e
    # you need to specify the arm though using robot.GRIPPER_ARM and robot.TRAY_ARM
    joint_pos_gripper_arm = robot.joint_pos(robot.GRIPPER_ARM)
    joint_pos_tray_arm = robot.joint_pos(robot.TRAY_ARM)
        
    # Specify arm for synchronised PTP movement
    # robot.home_conf is a tucked configuration, suitable for moving the base
    robot.move_PTP(robot.GRIPPER_ARM, robot.arm_home_conf)
    robot.move_PTP(robot.TRAY_ARM, robot.tray_home_conf)
    
    # Gripper closes and opens
    # Note how it doesn't close fully - it can't grasp anything smaller than that
    robot.close_gripper()
    robot.open_gripper()
    robot.close_gripper()
    robot.open_gripper()
    
    # There are three kinematic chains:
    # - robot.TRAY_ARM (end-effector, default)
    # - robot.GRIPPER_ARM (TCP, default)
    # - robot.GRIPPER_ARM (camera, set camera_link=True)
    tf = robot.forward_kinematics(robot.GRIPPER_ARM)
    # The origin of the kinematic chains are the base of the robot
    # All poses will be relative to that (and not world coordinates)
    print('transform', tf)
    
    # move to a certain target pose
    target_tf = kp.Transform(
        pos=[0.4, 0.0, 0.1],
        rot=[-np.pi, 0.0, 0]
    )
    target_conf = robot.inverse_kinematics(robot.GRIPPER_ARM, target_tf)
    robot.move_PTP(robot.GRIPPER_ARM, target_conf)
    # Note how the inverse kinematics prints out a pose error
    # The arm does not have a big reach 
    # - it cannot look "top-down" if z is too high
    # - it cannot look "top-down" if the position is too far
    # - you will need to move the base to help with that
    
    
    # We can establish alternative known configurations for the tray.
    # They can be useful for unloading the tray
    robot.move_PTP(robot.TRAY_ARM, robot.tray_home_conf2)

    
    
    
    # BASE
    # This code mobes base with some arbitrary movement, just as an example.
    a = 0
    while (robot.step() != -1):
        a += 0.005
        vx = 0.1*math.sin(a)+0.05
        vy = 0.1*math.cos(a)
        w =  0.01
        # Set velocities
        robot.set_mecanuum_control(vx, vy, w)


        # Get laser data from LiDAR and plot it
        lidar_data = np.array(robot.lidar.getRangeImage())
        cv2.imshow("lidar_data", np.tile(lidar_data, (10, 1)))
        # Get RGB data from camera and plot it
        bytess = robot.rgb_camera.getImage()
        rgb_data = np.array(np.frombuffer(bytess, np.uint8)).reshape((120, 160, 4))[:,:,:-1]
        cv2.imshow("rgb_camera", cv2.cvtColor(rgb_data, cv2.COLOR_RGB2BGR))
        
        cv2.waitKey(1)


if __name__ == '__main__':
    main()
    
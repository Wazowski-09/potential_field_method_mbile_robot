'''
- rclpy is the ROS2 Client Library for Python that is included with
any standard installation of ROS2 distribution.
- rclpy provides the standard Application Programming Interface (API)
'''

'''
Terminal 1
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source /home/mbuntu/practice_ep15/pf_mobile/install/setup.bash
ros2 launch mobile_robot gazebo_model.launch.py
'''

'''
Terminal 2
source /home/mbuntu/practice_ep15/pf_mobile/install/setup.bash
ros2 run mobile_robot controller_goal
'''

import numpy as np
import array
import math
import rclpy

# Node class is the main class of rclpy that implements the basic ROS2 nodes functionality
from rclpy.node import Node

'''
- geometry_msgs.msg.Twist is the type of the message that this code sends
- geometry_msgs.msg.Twist is a class containing components
of the linear and angular velocity vectors that are used to control the 2D mobile robot

- This message is sent throught the topic: /cmd_vel
'''
from geometry_msgs.msg import Twist

'''
- The sensor information is transferred as an odometry message
- the odometry message contains information about position, orientation, and velocities
of the robot. The topic name is '/odom1'
'''
from nav_msgs.msg import Odometry

'''
- The lidar sensor information
- the messages are received through the topic '/scan'
'''
from sensor_msgs.msg import LaserScan

# we use this function to convert the orientation expressed as a quaternion into an angle
from tf_transformations import euler_from_quaternion

# we need to track time
import time
# for math functions
import math

# TOPICS
topic1 = '/cmd_vel'
topic2 = '/odom1'
topic3 = '/scan'

class ControllerNode(Node):

    # constructor
    # stop_distance_u - ระยะห่างที่ต้องการให้หยุดก่อนถึงวัตถุ
    def __init__(self, kau, kthetau, stop_distance_u, eps_orient_u):

        super().__init__('controller_node')

        # control parameter for moving towards the object
        self.kap = kau
        # ktheta - control parameter for the orientation controller
        self.kthetap = kthetau
        # distance to stop in front of the object
        self.stop_distance = stop_distance_u
        # tolerance for orientation adjustment
        self.eps_orient = eps_orient_u

        # Odometry and Lidar messages
        self.OdometryMsg = Odometry()
        self.LidarMsg = LaserScan()

        # time tracking
        self.initialTime = time.time()
        self.msgOdometryTime = time.time()
        self.msgLidarTime = time.time()

        # control message
        self.controlVel = Twist()
        self.controlVel.linear.x = 0.0
        self.controlVel.linear.y = 0.0
        self.controlVel.linear.z = 0.0
        self.controlVel.angular.x = 0.0
        self.controlVel.angular.y = 0.0
        self.controlVel.angular.z = 0.0

        # Publisher & Subscribers
        self.ControlPublisher = self.create_publisher(Twist, topic1, 10)
        self.PoseSubscriber = self.create_subscription(Odometry, topic2, self.SensorCallbackPose, 10)
        self.LidarSubscriber = self.create_subscription(LaserScan, topic3, self.SensorCallbackLidar, 10)

        # Control frequency (0.05s = 20Hz)
        self.period = 0.05
        self.timer = self.create_timer(self.period, self.ControlFunction)

    # function used to compute the orientation angle error
    def orientationError(self, theta_, thetad_):
        if (thetad_ > np.pi/2) and (thetad_ <= np.pi):
            if (theta_ > - np.pi) and (theta_ <= -np.pi/2):
                theta_ = theta_ + 2*np.pi

        if (theta_ > np.pi/2) and (theta_ <= np.pi):
            if (thetad_ > - np.pi) and (thetad_ <= -np.pi/2):
                thetad_ = thetad_ + 2*np.pi

        errorOrientation = thetad_ - theta_
        return errorOrientation

    def SensorCallbackPose(self, receivedMsg):
        self.OdometryMsg = receivedMsg
        self.msgOdometryTime = time.time()

    def SensorCallbackLidar(self, receivedMsg):
        self.LidarMsg = receivedMsg
        self.msgLidarTime = time.time()

    def ControlFunction(self):
        ka = self.kap
        ktheta = self.kthetap

        # extract current position and orientation
        x = self.OdometryMsg.pose.pose.position.x
        y = self.OdometryMsg.pose.pose.position.y

        quat = self.OdometryMsg.pose.pose.orientation
        quatl = [quat.x, quat.y, quat.z, quat.w]
        (roll, pitch, yaw) = euler_from_quaternion(quatl)
        theta = yaw

        # extract lidar measurements
        LidarRanges = np.array(self.LidarMsg.ranges)
        angle_min = self.LidarMsg.angle_min
        angle_increment = self.LidarMsg.angle_increment

        # กรองเอาเฉพาะค่าที่ไม1่ใช่ inf (เจอวัตถุ)
        indices_not_inf = np.where(~np.isinf(LidarRanges))[0]
        obstacleYES = ~np.all(np.isinf(indices_not_inf))

        xvel = 0.0
        thetavel = 0.0

        if obstacleYES:
            # ค้นหาระยะที่ใกล้ที่สุดและมุมของวัตถุจาก LiDAR
            distances = LidarRanges[indices_not_inf]
            min_idx_in_filtered = np.argmin(distances)
            min_distance = distances[min_idx_in_filtered]
            original_index = indices_not_inf[min_idx_in_filtered]
            object_angle_relative = angle_min + original_index * angle_increment

            # คำนวณพิกัดของวัตถุในระบบพิกัดโลก
            xo = x + min_distance * np.cos(object_angle_relative + theta)
            yo = y + min_distance * np.sin(object_angle_relative + theta)

            # มุมเป้าหมายในการหันหน้าเข้าหาวัตถุโดยตรง
            thetaD = np.arctan2(yo - y, xo - x)
            eorient = self.orientationError(theta, thetaD)

            # ตรวจสอบว่าถึงระยะหยุดหน้าวัตถุหรือยัง
            if min_distance <= self.stop_distance:
                # หยุดเมื่อถึงหน้าวัตถุตามต้องการ
                xvel = 0.0
                thetavel = 0.0
                print(f"Reached the object! Distance: {min_distance:.3f}m")
            else:
                # หากยังไม่ถึงระยะหยุด ให้ทำการควบคุมการเคลื่อนที่
                if np.abs(eorient) > np.abs(self.eps_orient):
                    # หมุนปรับทิศทางก่อน
                    thetavel = ktheta * eorient
                    xvel = 0.0
                else:
                    # เดินหน้าเข้าหาวัตถุพร้อมปรับทิศทาง
                    thetavel = ktheta * eorient
                    xvel = ka * (min_distance - self.stop_distance) # ความเร็วแปรผันตามระยะทางที่เหลือ
                    
                    # จำกัดความเร็วไม่ให้เกินกำหนด
                    if xvel > 1.5:
                        xvel = 1.5
                    elif xvel < 0.1:
                        xvel = 0.1
        else:
            # ถ้าไม่พบวัตถุให้หยุดรอดูก่อน
            xvel = 0.0
            thetavel = 0.0
            print("Searching for object...")

        # ส่งคำสั่งควบคุมความเร็วผ่าน Twist message
        self.controlVel.linear.x = xvel
        self.controlVel.linear.y = 0.0
        self.controlVel.linear.z = 0.0
        self.controlVel.angular.x = 0.0
        self.controlVel.angular.y = 0.0
        self.controlVel.angular.z = thetavel

        print("Sending the control command")
        self.ControlPublisher.publish(self.controlVel)

        # Log ข้อมูลเวลาและตำแหน่ง
        timeDiff = self.msgOdometryTime - self.initialTime
        print(f"Time,x,y,theta:({timeDiff:.3f},{x:.3f},{y:.3f},{theta:.3f})")

def main(args=None):
    rclpy.init(args=args)

    # กำหนดค่าพารามิเตอร์ควบคุม
    ka_u = 1.0          # อัตราเร่ง/ความเร็วในการเข้าหาวัตถุ
    ktheta_u = 4.0      # ค่าพารามิเตอร์ควบคุมการหมุน
    stop_distance_u = 0.6 # ระยะห่างที่ต้องการให้หยุดหน้าวัตถุ (หน่วยเป็นเมตร)
    eps_orient_u = np.pi/10 # ค่าความคลาดเคลื่อนมุมที่ยอมรับได้

    # สร้าง Node
    TestNode = ControllerNode(ka_u, ktheta_u, stop_distance_u, eps_orient_u)

    # เริ่มรัน Node
    rclpy.spin(TestNode)
    TestNode.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
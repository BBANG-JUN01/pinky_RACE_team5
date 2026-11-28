import math,time
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from .config import Config
from .sensing import Scan
import numpy as np

def sensor_qos():return QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
def latch():return QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
def parameters(node):
    cfg=Config(**{k:node.declare_parameter(k,v).value for k,v in vars(Config()).items()})
    return cfg.validate()
def stamp(msg):return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
def ros_now(node):return node.get_clock().now().nanoseconds*1e-9
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def scan_data(msg):return Scan(np.asarray(msg.ranges,float),msg.angle_min,msg.angle_increment,msg.range_min,msg.range_max,stamp(msg),msg.time_increment*max(0,len(msg.ranges)-1))
def odom_pose(msg):
    p=msg.pose.pose
    return np.array([p.position.x,p.position.y,yaw(p.orientation)])
def velocity(msg):return float(msg.twist.twist.linear.x),float(msg.twist.twist.angular.z)

def fresh(node,msg,rx,limit):
    if msg is None:return False
    age=ros_now(node)-stamp(msg)
    return -.05<=age<=limit and time.monotonic()-rx<=limit

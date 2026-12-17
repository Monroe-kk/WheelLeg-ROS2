#!/usr/bin/env python3
"""Mask returns inside the robot's 0.35 m swept radius."""
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Float64MultiArray
from math import hypot,atan2,acos,sin,cos
rclpy.init()
node=rclpy.create_node('lidar_mask')
# RViz uses a tree. Reconstruct each moving bar from the encoders while
# Gazebo solves the extra closed-chain hinge separately.
tf=TransformBroadcaster(node)
def legs(msg):
    if len(msg.data)<18:return
    frames=[]
    stamp=rclpy.time.Time(nanoseconds=round(msg.data[0]*1e9)).to_msg()
    for k,side in enumerate(['l','r']):
        x,h=msg.data[14+2*k:16+2*k]
        d=hypot(x,h)
        if d<.01:continue
        def bend(r,a,b):return acos(max(-1,min(1,(r*r+a*a-b*b)/(2*a*r))))
        a=atan2(-x,h)+bend(d,.154,.144)
        b=atan2(-x,h)-bend(d,.144,.154)
        u,v=a-bend(.19,.154,.144),b+bend(.19,.144,.154)
        for name,r,pitch,angle in [('upper',0.,a,u),('rocker',0.,b,v),('shank',.154,a,v),('tie',.086,b+3.14159265359/9-3.14159265359,u)]:
            f=TransformStamped()
            f.header.stamp=stamp
            f.header.frame_id='base_link'
            f.child_frame_id=side+'_'+name
            pos=f.transform.translation
            pos.x=-r*sin(pitch)
            pos.y=-.142 if k else .142
            pos.z=.19-r*cos(pitch)
            f.transform.rotation.y=sin(angle/2)
            f.transform.rotation.w=cos(angle/2)
            frames.append(f)
    if frames:tf.sendTransform(frames)
node.create_subscription(Float64MultiArray,'inertial',legs,qos_profile_sensor_data)
pub=node.create_publisher(LaserScan,'scan',10)
def filter_scan(msg):
    msg.range_min=.35
    for i,v in enumerate(msg.ranges):
        if v < msg.range_min:
            msg.ranges[i]=float('nan')
    pub.publish(msg)
node.create_subscription(LaserScan,'scan_raw',filter_scan,qos_profile_sensor_data)
try:
    rclpy.spin(node)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
finally:
    node.destroy_node()
    rclpy.try_shutdown()

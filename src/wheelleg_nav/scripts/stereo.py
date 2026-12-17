#!/usr/bin/env python3
"""Metric stereo VO, independent of Gazebo state. Images are paired by stamp."""
import math
import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import Image
from std_msgs.msg import Float64MultiArray

cv2.setNumThreads(1)
f=320/math.tan(1.15/2)
K=np.array([[f,0,320],[0,f,240],[0,0,1.]])
def motion(L,R,N,dt):
    p=cv2.goodFeaturesToTrack(L,200,.012,8)
    if p is None or len(p)<12:return
    right,m,_=cv2.calcOpticalFlowPyrLK(L,R,p,None)
    after,n,_=cv2.calcOpticalFlowPyrLK(L,N,p,None)
    u,v=p[:,0,:].T
    disparity=u-right[:,0,0]
    ok=((m*n).ravel()>0)&(abs(v-right[:,0,1])<1.2)&(disparity>5)&(disparity<105)
    if ok.sum()<12:return
    z=.085*f/disparity[ok]
    points=np.column_stack(((u[ok]-320)*z/f,(v[ok]-240)*z/f,z))
    good,rv,t,idx=cv2.solvePnPRansac(points,after[ok],K,None,reprojectionError=1.6,iterationsCount=60)
    if not good or idx is None or len(idx)<max(10,.56*len(points)):return
    rot=cv2.Rodrigues(rv)[0].T
    dp=-rot@t
    # Optical coordinates right/down/forward. Remove camera pitch lever arm.
    return float((dp[2,0]-.365*math.atan2(rot[2,1],rot[1,1]))/dt),float(-math.atan2(rot[0,2],rot[2,2])/dt)

def main():
    rclpy.init()
    node=rclpy.create_node('stereo_odometry')
    pub=node.create_publisher(Float64MultiArray,'vo_twist',3)
    pending=[{},{}]
    prev=None
    def ingest(m,i):
        nonlocal prev
        t=m.header.stamp.sec+1e-9*m.header.stamp.nanosec
        img=cv2.cvtColor(np.frombuffer(m.data,np.uint8).reshape(m.height,m.width,3),cv2.COLOR_RGB2GRAY)
        pending[i][t]=img
        while len(pending[i])>6:pending[i].pop(next(iter(pending[i])))
        if not pending[1-i]:return
        k=min(pending[1-i],key=lambda x:abs(x-t))
        if abs(k-t)>.006:return
        pair=(pending[0].pop(t if i==0 else k),pending[1].pop(k if i==0 else t))
        if prev and .06<t-prev[0]<.31:
            dt=t-prev[0]
            try: result=motion(*prev[1],pair[0],dt)
            except cv2.error: result=None
            if result:pub.publish(Float64MultiArray(data=[t,*result,dt]))
        prev=(t,pair)
    for i,name in enumerate(['wheelleg_camera','right_camera']):
        node.create_subscription(Image,'/'+name+'/image_raw',lambda m,j=i:ingest(m,j),qos)
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()

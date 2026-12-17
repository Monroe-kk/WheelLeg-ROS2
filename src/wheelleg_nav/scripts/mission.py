#!/usr/bin/env python3
import csv
import os
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from gazebo_msgs.msg import ModelStates
from coupler import Packet, dock
from sensor_msgs.msg import CameraInfo
from tf2_ros import Buffer, TransformListener, TransformException
import json
import math
import sys
import time
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as sensor
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, OccupancyGrid, Path as Plan
from sensor_msgs.msg import Image, LaserScan
from cv_bridge import CvBridge

def pose(p):
    q=p.orientation
    return (p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))

def wrap(a):
    return math.atan2(math.sin(a),math.cos(a))

def sat(x,limit):
    return max(-limit,min(limit,x))

class Mission(Node):
    def __init__(self,mode,root):
        super().__init__('inspection')
        self.root=root
        self.mode=mode
        self.buf=Buffer()
        self.listener=TransformListener(self.buf,self)
        self.global_pose=None
        self.a=self.b=self.scan=self.grid=self.frame=None
        self.seq=0
        self.bridge=CvBridge()
        self.vel=self.create_publisher(Twist,'/cmd_vel',5)
        self.other=self.create_publisher(Twist,'/peer/cmd_vel',5)
        self.create_subscription(Odometry,'/odom',self.odom,sensor)
        self.create_subscription(Odometry,'/peer/odom',lambda m:setattr(self,'b',pose(m.pose.pose)),sensor)
        self.create_subscription(LaserScan,'/scan',self.laser,sensor)
        self.create_subscription(OccupancyGrid,'/map',lambda m:setattr(self,'grid',m),10)
        self.create_subscription(Image,'/wheelleg_camera/image_raw',self.image,sensor)
        self.stage='init'
        self.logfile=open(root/(mode+'.csv'),'w',buffering=1)
        self.log=csv.writer(self.logfile)
        self.log.writerow(['sim_s','stage','x','y','yaw','min_scan','peer_x','peer_y','peer_yaw'])
        self.next_log=0
        self.metrics={}
        self.frames=root/'frames'
        self.frames.mkdir(exist_ok=True)
        self.next_frame=0.
        self.side=None
        if mode!='map':
            self.mech=None
            self.inertia=[None,None]
            self.aft=self.landing=self.stern=self.bow=self.peer_img=None
            self.turn_back=False
            self.create_subscription(LaserScan,'/aft_range',lambda m:setattr(self,'aft',m),sensor)
            self.create_subscription(LaserScan,'/stern_range',lambda m:setattr(self,'stern',m),sensor)
            self.create_subscription(LaserScan,'/bow_range',lambda m:setattr(self,'bow',m),sensor)
            self.create_subscription(Image,'/peer_camera/image_raw',lambda m:self.image(m,True),sensor)
            self.create_subscription(LaserScan,'/landing_range',lambda m:setattr(self,'landing',m),sensor)
            self.legs=[self.create_publisher(Packet,p+'leg_targets',1) for p in ['/','/peer/']]
            self.brace=self.create_publisher(Packet,'/brace',1)
            self.motors=self.create_publisher(Packet,'/servo_targets',3)
            self.create_subscription(Packet,'/mechanism',lambda m:setattr(self,'mech',m.data),sensor)
            for i,topic in enumerate(['/inertial','/peer/inertial']):
                self.create_subscription(Packet,topic,lambda m,j=i:self.inertia.__setitem__(j,m.data),sensor)
            self.create_subscription(Image,'/witness/image_raw',self.witness,sensor)

    def witness(self,m):
        self.side=self.bridge.imgmsg_to_cv2(m,'bgr8')
        if self.stage in ('visual','transfer','lock','capture','unlock','separate'):
            cv2.imwrite(str(self.frames/f'side_{self.now():.3f}.jpg'),self.side)
        if self.stage=='lock':
            cv2.imwrite(str(self.root/'pair.png'),self.side)


    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def odom(self,m):
        self.a=pose(m.pose.pose)
        try:
            tf=self.buf.lookup_transform("map","odom",rclpy.time.Time()).transform
            a=2*math.atan2(tf.rotation.z,tf.rotation.w)
            x,y,h=self.a
            self.global_pose=(tf.translation.x+math.cos(a)*x-math.sin(a)*y,tf.translation.y+math.sin(a)*x+math.cos(a)*y,wrap(h+a))
        except TransformException:
            pass
        if self.now()>=self.next_log:
            self.log.writerow([round(self.now(),3),self.stage,*(self.global_pose or self.a),self.scan,*(self.b or ['']*3)])
            self.next_log=self.now()+.1

    def laser(self,m):
        reading=min((v for v in m.ranges if .36<=v<=m.range_max),default=0.)
        self.history=(getattr(self,"history",[])+[reading])[-3:]
        self.scan=float(np.median(self.history))
        self.scan_time=self.now()

    def image(self,m,other=False):
        if other!=getattr(self,'turn_back',False):return
        self.frame=self.bridge.imgmsg_to_cv2(m,'bgr8')
        if self.now()>=self.next_frame:
            cv2.imwrite(str(self.frames/f'{self.mode}_{self.now():.3f}.jpg'),self.frame)
            self.next_frame=self.now()+.25
        self.seq+=1
        self.frame_time=m.header.stamp.sec+m.header.stamp.nanosec*1e-9

    def tick(self):
        rclpy.spin_once(self,timeout_sec=.05)
        if time.monotonic()>self.deadline:
            raise RuntimeError('Timeout at '+self.stage)

    def wait(self,condition,timeout=100):
        self.deadline=time.monotonic()+timeout
        while not condition():
            self.tick()

    def pause(self,t):
        end=self.now()+t
        self.wait(lambda:self.now()>=end,30)

    def cmd(self,v=0.,w=0.,peer=False):
        msg=Twist()
        msg.linear.x=float(v)
        msg.angular.z=float(w)
        (self.other if peer else self.vel).publish(msg)

    def mapping(self):
        self.wait(lambda:self.grid and self.global_pose and self.frame is not None and self.scan)
        cv2.imwrite(str(self.root/'start.png'),self.frame)
        route=[(.55,1.55),(3.9,1.55),(5,1.05),(4.65,-.9),(3.7,-1.43),(.3,-1.58),(0,0)]
        if os.getenv("ROUGH"):route=[(.02,2.72),(4.65,2.72),(4.65,.18),(2.02,.15),(2.02,-2.19),(.09,-2.19),(0,0)]
        for i,(tx,ty) in enumerate(route):
            self.stage='survey'+str(i)
            self.deadline=time.monotonic()+180
            while True:
                self.tick()
                x,y,h=self.global_pose
                d=math.hypot(tx-x,ty-y)
                if d<.065:
                    break
                if self.scan<.385 or self.now()-self.scan_time>2:
                    raise RuntimeError(f'Scan stop {self.scan}, age {self.now()-self.scan_time}')
                err=wrap(math.atan2(ty-y,tx-x)-h)
                self.cmd(min(.41,.98*d)*max(0,1-abs(err)*1.7),sat(1.9*err,1.02))
            self.cmd()
            print(self.stage,self.global_pose,self.scan,flush=True)
        self.stage='return'
        self.deadline=time.monotonic()+70
        while abs(self.global_pose[2])>.025:
            self.tick()
            self.cmd(0,sat(-2.2*self.global_pose[2],1.))
        self.cmd()
        self.pause(2.4)
        self.metrics.update(waypoints=len(route),end=self.global_pose,occupied=sum(v>65 for v in self.grid.data))
        assert self.metrics['occupied']>100
        # Quiesce the scan callback before saving the map and closing the node.
        from slam_toolbox.srv import Pause
        pause=self.create_client(Pause,'/slam_toolbox/pause_new_measurements')
        if pause.wait_for_service(timeout_sec=3):
            f=pause.call_async(Pause.Request())
            self.wait(f.done,8)
            self.metrics['paused']=bool(f.result().status)
            self.pause(.6)

    def truth(self,m):
        # Evaluation only. Controller decisions use odometry, AMCL, lidar and camera.
        if 'peer' not in m.name or 'survey' not in m.name:
            return
        self.actual=[pose(m.pose[m.name.index(k)]) for k in ('survey','peer')]
        self.audit.writerow([self.now(),self.stage,*self.actual[0],*self.actual[1]])

    def path(self,m):
        if m.poses and self.stage.startswith('goal'):
            pts=[(v.pose.position.x,v.pose.position.y) for v in m.poses]
            self.plans.setdefault(self.stage,[]).append(pts)

    def goal(self,name,x,y,yaw):
        self.stage=name
        req=NavigateToPose.Goal()
        p=req.pose
        p.header.frame_id='map'
        p.header.stamp=self.get_clock().now().to_msg()
        p.pose.position.x=float(x)
        p.pose.position.y=float(y)
        p.pose.orientation.z=math.sin(yaw/2)
        p.pose.orientation.w=math.cos(yaw/2)
        start=self.now()
        future=self.action.send_goal_async(req)
        self.wait(future.done,20)
        handle=future.result()
        if not handle.accepted:
            raise RuntimeError('Nav2 rejected '+name)
        result=handle.get_result_async()
        try:
            self.wait(result.done,360)
        except Exception:
            handle.cancel_goal_async()
            raise
        self.pause(1.5)
        status=result.result().status
        self.metrics[name]=dict(target=[x,y,yaw],estimate=self.global_pose,actual=self.actual[0],
             error_m=math.dist((x,y),self.actual[0][:2]),status=status,seconds=self.now()-start,
             plans=len(self.plans.get(name,[])))
        print(name,self.metrics[name],flush=True)
        (self.root/'plans.json').write_text(json.dumps(self.plans))
        cv2.imwrite(str(self.root/(name+'.png')),self.frame)
        if status!=4:
            raise RuntimeError('Nav2 failed '+name)

    def navigation(self):
        if os.getenv('SOLO'):
            self.stage='single'
            self.wait(lambda:self.inertia[0] and self.a)
            self.pause(1.6)
            start=self.now()
            peak=0.
            while self.now()-start<8:
                self.tick()
                peak=max(peak,abs(self.inertia[0][1]))
                if peak>.55:break
                self.cmd(.41)
            self.cmd()
            self.metrics.update(duration=self.now()-start,peak_estimate_deg=math.degrees(peak))
            self.pause(.5)
            return
        self.plans={}
        self.actual=self.amcl=self.fx=None
        self.audit=csv.writer(open(self.root/'ground_truth.csv','w',buffering=1))
        self.audit.writerow(['sim_s','stage','ax','ay','ah','bx','by','bh'])
        self.create_subscription(ModelStates,'/gazebo/model_states',self.truth,sensor)
        self.create_subscription(Plan,'/plan',self.path,10)
        self.create_subscription(CameraInfo,'/wheelleg_camera/camera_info',lambda m:setattr(self,'fx',m.k[0]),sensor)
        self.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',lambda m:setattr(self,'amcl',m),10)
        self.wait(lambda:self.actual and self.side is not None and self.fx and self.b and self.a and self.mech and all(self.inertia))
        if self.mode=='trial':
            self.pause(1.6)
            return dock(self)
        init=self.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
        self.action=ActionClient(self,NavigateToPose,'navigate_to_pose')
        self.wait(lambda:self.actual and self.side is not None and self.fx and self.b and self.a and self.scan and self.action.server_is_ready())
        self.stage='localize'
        p=PoseWithCovarianceStamped()
        p.header.frame_id='map'
        p.pose.pose.orientation.w=1.
        for i in [0,7,35]:
            p.pose.covariance[i]=.0025
        for _ in range(25):
            p.header.stamp=self.get_clock().now().to_msg()
            init.publish(p)
            self.pause(1.)
            if self.amcl and self.global_pose:
                break
        if not self.global_pose or not self.amcl:
            raise RuntimeError('AMCL not ready')
        print('AMCL',self.global_pose,'B',self.b,flush=True)
        self.stage='rendezvous'
        self.deadline=time.monotonic()+90
        while self.b[0]<.58:
            self.tick()
            self.cmd(min(.22,.88*(.604-self.b[0])),sat(-2*self.b[2],.3),True)
        self.cmd(peer=True)
        self.pause(1.5)
        self.metrics['peer_travel_m']=self.b[0]
        print('Peer ready',self.b,flush=True)
        self.goal("goal1",*((.15,-2.08,0.) if os.getenv("ROUGH") else (.68,-1.18,.2)))
        self.goal('goal2',4.12,0.,0.)
        dock(self)

    def set_motor(self,angles):
        self.motors.publish(Packet(data=angles.tolist()))

def main():
    rclpy.init()
    mode,folder=sys.argv[1:3]
    node=Mission(mode,Path(folder))
    try:
        node.mapping() if mode=='map' else node.navigation()
        print(node.metrics,flush=True)
        (node.root/(mode+'.json')).write_text(json.dumps(node.metrics,indent=2))
    except (KeyboardInterrupt, ExternalShutdownException):
        raise SystemExit(130)
    except Exception as exc:
        (node.root/'failure.json').write_text(json.dumps(dict(error=str(exc),stage=node.stage,**node.metrics),indent=2))
        raise
    finally:
        if rclpy.ok():
            node.cmd()
            node.cmd(peer=True)
        node.logfile.close()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__=='__main__':
    main()

#!/usr/bin/env python3
"""Geometry in metres, robot x forward, y left, z up. Radians throughout."""
import csv, math, os
import numpy as np
import cv2
from std_msgs.msg import Float64MultiArray as Packet

def rx(x):
    c,s=math.cos(x),math.sin(x)
    return np.array([[1,0,0],[0,c,-s],[0,s,c]])
def ry(x):
    c,s=math.cos(x),math.sin(x)
    return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def rz(x):
    c,s=math.cos(x),math.sin(x)
    return np.array([[c,-s,0],[s,c,0],[0,0,1]])

# A spherical chain is closed when the second and third axes are orthogonal.
# The continuous root around q=0 is fixed by the assembly branch.
eta=np.arange(3)*2*np.pi/3
W=np.array([[0,-np.sin(a),np.cos(a)] for a in eta])
def ik(R):
    x,y,z=R@W.T
    k=-x/np.maximum(1e-9,np.sqrt(3)*np.hypot(y,z))
    if np.any(abs(k)>=.99):raise ValueError('unreachable tool orientation')
    q=np.arctan2(z,y)-np.arccos(k)-eta
    q=np.arctan2(np.sin(q),np.cos(q))
    if max(abs(q))>1.03:raise ValueError('drive limit')
    return q

def fk(q):
    axes=np.column_stack((np.full(3,.5),np.sqrt(.75)*np.cos(eta+q),np.sqrt(.75)*np.sin(eta+q)))
    R=rx(np.mean(q))
    for _ in range(6):
        v=W@R.T
        err=(v*axes).sum(axis=1)
        if max(abs(err))<1e-8:return R
        J=np.cross(v,axes)
        if np.linalg.cond(J)>30:break
        R=cv2.Rodrigues(np.linalg.solve(J,-err))[0]@R
    raise ValueError('parallel singularity')

def angles(R):
    return np.array([math.atan2(R[2,1],R[2,2]),math.asin(np.clip(-R[2,0],-1,1)),math.atan2(R[1,0],R[0,0])])

C=np.array([[0,0,1],[-1,0,0],[0,-1,0.]])
TAG_SIDE=.09  # actual outer black square, excluding the white quiet zone
corners=np.array([[-1,-1,0],[1,-1,0],[1,1,0],[-1,1,0]],float)*(TAG_SIDE/2)
dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
params=cv2.aruco.DetectorParameters_create()
params.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX

def observe(img,f):
    pts,ids,_=cv2.aruco.detectMarkers(img,dictionary,parameters=params)
    if ids is None or 7 not in ids:return
    pix=pts[list(ids.ravel()).index(7)][0].astype(float)
    K=np.array([[f,0,320.],[0,f,240.],[0,0,1]])
    ok,r,t=cv2.solvePnP(corners,pix,K,None)
    if not ok or t[2,0]<.14:return
    residual=np.sqrt(np.mean((cv2.projectPoints(corners,r,t,K,None)[0][:,0]-pix)**2))
    if residual>1.8:return
    R=C@cv2.Rodrigues(r)[0]@C.T
    if R[0,0]<.82:return
    return np.r_[C@t.ravel(),angles(R)],residual,pix

class Relative:
    """Local six-state error filter for the peer tag in the active body frame.
    Integrate both body twists about their axles, then correct by PnP/IMU.
    """
    def __init__(self):
        self.x=None
        self.n=0
    def update(self,t,m,a,b,rms):
        # The other robot stands still except for LQR micro-movements.
        sig=np.array([.002+.004*m[0]**2,.001,.001,.009,.018+.08*m[0]**2,.018+.08*m[0]**2])
        R=np.diag(sig**2)*(1+rms*rms)
        if self.x is None:
            self.x=m.copy()
            self.P=R.copy()
        else:
            dt=np.clip(t-self.t,.001,.4)
            x=self.x
            da,db=a[1]-self.pa,b[1]-self.pb
            wa,wb=a[4]*dt,b[4]*dt
            turn=ry(-da)@rz(-wa)
            ra=np.array([.155,0,.365])
            rb=np.array([-.199,0,.365])
            r=rz(x[5])@ry(x[4])@rx(x[3])
            body=r@np.array([b[3]*dt,0,0])-np.array([a[3]*dt,0,0])
            x[:3]=turn@(x[:3]+ra+body+r@((rz(wb)@ry(db)-np.eye(3))@rb))-ra
            x[3:]=angles(turn@r@rz(wb)@ry(db))
            F=np.eye(6)
            F[:3,:3]=turn
            self.P=F@self.P@F.T+np.diag(np.array([.002,.00065,.00055,.001,.002,.002])**2)*(dt/.1)
            # PnP weights decrease with range and corner reprojection residual.
            K=self.P@np.linalg.inv(self.P+R)
            self.x+=K@(m-self.x)
            self.P=(np.eye(6)-K)@self.P
        # Relative tilt from both IMUs constrains the planar tag ambiguity.
        k=self.P[4,4]/(self.P[4,4]+.002**2)
        self.x[4]+=k*(b[1]-a[1]-self.x[4])
        self.P[4,4]*=1-k
        self.t,self.pa,self.pb=t,a[1],b[1]
        self.n+=1
        return self.x.copy()

def dock(node,back=False):
    # Reuse the same calibrated tracking loop with exchanged roles on the apron.
    idx=int(back)
    prefix='return_' if back else ''
    record={} if back else node.metrics
    def command(v=0.,w=0.):node.cmd(v,w,peer=back)
    def stage(k):node.stage=prefix+k
    def save(k,img):cv2.imwrite(str(node.root/(prefix+k+'.png')),img)

    mode=os.getenv('RR_TRIAL','fusion')
    if not back and mode=='fusion' and (node.mode!='trial' or os.getenv('RR_CYCLE')):
        node.stage='elevate'
        for h in (.206,.19):
            for pub in node.legs: pub.publish(Packet(data=[0.,h,0.,h,0.]))
            node.pause(1.3)
    height=.19
    stage('visual')
    node.deadline=__import__('time').monotonic()+140
    start=node.now()
    log=csv.writer(open(node.root/(prefix+'servo.csv'),'w',buffering=1))
    log.writerow('sim_s,z,u,yaw,v,w,raw_y,raw_z,raw_pitch,raw_yaw,dy,dz,pitch_target,yaw_target,tool_pitch,tool_yaw,rms_px,updates'.split(','))
    filt=Relative()
    seen=node.seq
    last=start
    count=0
    while not node.mech[7]:
        node.tick()
        if node.now()-start>28:raise RuntimeError('no three-jaw retention')
        if node.now()-last>2.5:raise RuntimeError('tag lost')
        if node.seq==seen:continue
        seen=node.seq
        img=node.frame.copy()
        obs=observe(img,node.fx)
        if obs is None:
            command()
            cv2.imwrite(str(node.root/'lost.png'),img)
            continue
        last=node.now()
        raw,rms,pix=obs
        m=raw.copy()
        if mode=='fusion':
            a,b=node.inertia[::(-1 if back else 1)]
            if max(abs(node.frame_time-k[0]) for k in [a,b,node.mech])>.25:
                command()
                continue
            m=filt.update(node.frame_time,raw,a,b,rms)
        x,y,z,roll,pitch,yaw=m
        R=rz(yaw)@ry(pitch)@rx(roll)
        # Target shoulder centre, 4 mm past the jaw plane at closure.
        aim=m[:3]+np.array([-.059,0,.14])+R@np.array([-.097,0,-.14])
        ahead=aim[0]-.086
        if mode=='fusion' and ahead>.075:
            # The chassis removes persistent height bias, the head handles fast residuals.
            height=float(np.clip(height+np.clip(.21*aim[2],-.0014,.0014),.184,.218))
            node.legs[idx].publish(Packet(data=[0.,height,0.,height,0.]))
        # When both laser fans see the same wall, measure relative yaw
        # independently of the almost fronto-parallel marker. Centre the
        # two axles on the observed line of centres before the brake engages.
        align=None
        if mode=='fusion' and os.getenv('ROUGH') and x<.355:
            from gait import wall
            try:
                ax,aa=wall(node,back,idx)
                bx,ba=wall(node,back,1-idx)
                if abs(abs(bx-ax)-x-.354)<.055:
                    delta=ba-aa
                    line=math.atan2(y+.199*math.sin(delta),x+.155+.199*math.cos(delta))
                    align=(line,line-delta)
            except (RuntimeError,AttributeError):
                pass
        tool=angles(fk(np.array(node.mech[1:4])))
        # Pursue a point behind the marker until the port is on the centreline.
        look=y-np.clip(yaw,-.20,.20)*min(.22,max(.0,x-.275)*.55)
        w=np.clip(1.9*math.atan2(look,max(.23,x)), -.38,.38)
        v=min(.175,max(.028,.62*ahead))
        if abs(look)>.11:v*=.5
        if ahead<.06:w=np.clip(w,-.045,.045)
        if align is not None:
            w=np.clip(2.*align[0],-.085,.085)
            node.cmd(0.,np.clip(2.*align[1],-.085,.085),peer=not back)
            if max(map(abs,align))>.02 and ahead>.046:v=min(v,.025)
        if ahead<-.004:v=0.
        if ahead<-.016 and not node.mech[7]:
            command()
            raise RuntimeError('past retention window without lock')
        if ahead<.105:v=min(.031,v)
        # Align the shoulder, not just the nose. Blend axis alignment with
        # lateral compensation as the head enters the insertion corridor.
        beta=np.clip(.075/max(.085,aim[0]),.18,.85)
        pt=np.clip((1-beta)*pitch-beta*math.atan2(aim[2],.086),-.113,.113)
        yt=np.clip((1-beta)*yaw+beta*math.atan2(aim[1],.086),-.113,.113)
        if ahead>.28:pt=yt=0.
        if mode=='fixed':pt=yt=0.
        if mode=='fusion':
            pt+=.12*(pt-tool[1])
            yt+=.12*(yt-tool[2])
        node.set_motor(ik(rz(yt)@ry(pt)))
        command(v,w)
        u=pix[:,0].mean()-320
        count+=1
        log.writerow([last,x,u,yaw,v,w,*raw[1:3],*raw[4:6],*aim[1:3],pt,yt,*tool[1:],rms,filt.n])
        cv2.polylines(img,[pix.astype(np.int32)],True,(40,220,90),2)
        cv2.putText(img,f'ID 7   {x:.3f} m   {mode}',(12,33),0,.72,(20,220,255),2)
        if count==1:
            record['start_z_m']=float(x)
            cv2.imwrite(str(node.root/(prefix+'acquire.png')),img)
        if count%4==1:cv2.imwrite(str(node.root/(prefix+'align.png')),img)
        if count%30==1:print('visual',count,np.round(m,4),np.round(aim,4),flush=True)
    command()
    node.cmd(peer=not back)
    record['height_set_m']=height
    stage('capture')
    node.pause(.25)
    a,b=node.actual
    record.update(tag=7,frames=count,final_z_m=float(x),offset_px=float(u),
        lateral_m=abs(b[1]-a[1]),heading_deg=abs(math.degrees(math.remainder(a[2]-b[2],2*math.pi))),
        center_m=math.dist(a[:2],b[:2]),latched=True,updates=filt.n,mode=mode)
    stage('lock')
    node.pause(.65)
    cv2.imwrite(str(node.root/(prefix+'pair.png')),node.frame if back else node.side)
    print('Retained',record,flush=True)
    if node.mode=='trial' and not os.getenv('RR_CYCLE'):return
    from gait import walk
    if back:
        node.metrics['redock']=record
        walk(node,height,True)
        return release(node,pt,yt,True)
    node.stage='transfer' 
    t=node.now()
    a0,b0=node.a,node.b
    while True:
        node.tick()
        moved=.5*(math.dist(a0[:2],node.a[:2])+math.dist(b0[:2],node.b[:2]))
        if not node.mech[7] or node.now()-t>7:raise RuntimeError('retention or transfer failure')
        if moved>=.248:break
        speed=np.clip(1.7*(.25-moved),.045,.11)
        node.cmd(speed)
        node.cmd(speed,peer=True)
    node.cmd()
    node.cmd(peer=True)
    node.pause(1.1)
    c,d=node.actual
    node.metrics.update(travel_a_m=math.dist(c[:2],a[:2]),travel_b_m=math.dist(d[:2],b[:2]),
                         center_after_m=math.dist(c[:2],d[:2]))
    cv2.imwrite(str(node.root/'transfer.png'),node.side)
    if not os.getenv("APRON_TEST") and not walk(node,height):return
    if os.getenv('ROUGH'):
        reverse(node,pt,yt)
        return dock(node,True)
    release(node,pt,yt,False)

def release(node,pt,yt,back,turn=False):
    node.stage='top_unlock' if turn else 'unlock'
    node.set_motor(ik(rz(yt)@ry(pt)@rx(.525)))
    node.wait(lambda:node.mech[8]>0,16)
    node.stage='split' if turn else 'separate'
    t=node.now()
    node.deadline=__import__('time').monotonic()+45
    if turn:
        from gait import wall
        # Once the docking head is clear, cancel the initial lateral
        # offset (~0.66*sin(yaw)) over the remaining 0.35 m on the landing.
        initial_yaw=wall(node)[1]
        split_yaw=float(np.clip(-2.15*initial_yaw,-.145,.145))
    while node.now()-t<(3.1 if turn else 2.5):
        node.tick()
        # Make space on the platform by moving the former leader further inland.
        w=0.
        if turn and node.now()-t>.45:
            w=float(np.clip(4.*(split_yaw-wall(node)[1]),-.48,.48))
        node.cmd(.135 if turn or back else -.125,w,peer=turn)
    node.cmd(peer=turn)
    node.pause(1.)
    node.set_motor(np.zeros(3))
    node.pause(.85)
    a,b=node.actual
    if not turn:
        node.metrics.update(released=True,separated_m=math.dist(a[:2],b[:2]))
    cv2.imwrite(str(node.root/('top_split.png' if turn else 'separated.png')),node.frame)

def reverse(node,pt,yt):
    from gait import wall
    release(node,pt,yt,False,True)
    node.stage='turn'
    for pub in node.legs:pub.publish(Packet(data=[0.,.19,0.,.19,0.]))
    node.pause(1.)
    node.deadline=__import__('time').monotonic()+60
    # Separate turn targets, as B is no longer parallel to A after the split.
    turns=[math.pi-wall(node,False,i)[1] for i in (0,1)]
    old=[node.a[2],node.b[2]]
    total=[0.,0.]
    t=node.now()
    while True:
        node.tick()
        for i,p in enumerate([node.a,node.b]):
            total[i]+=math.remainder(p[2]-old[i],2*math.pi)
            old[i]=p[2]
            left=turns[i]-total[i]
            node.cmd(0.,np.clip(2.15*left,-1.10,1.10),peer=bool(i))
        if max(abs(x-y) for x,y in zip(turns,total))<.018:break
        if node.now()-t>12:raise RuntimeError('turn did not settle')
    node.cmd()
    node.cmd(peer=True)
    node.pause(1.)
    # Align each robot independently against the end wall using its aft fan.
    t=node.now()
    while node.now()-t<2.2:
        node.tick()
        for i in (0,1):
            error=wall(node,True,i)[1]
            node.cmd(0.,np.clip(-3.*error,-.18,.18),peer=bool(i))
    node.cmd()
    node.cmd(peer=True)
    node.pause(.5)
    node.turn_back=True
    node.brace.publish(Packet(data=[2.]))
    node.wait(lambda:node.mech[10] and not node.mech[8],8)
    node.metrics['turn_deg']=np.degrees(total).tolist()
    print('turned',node.metrics['turn_deg'],flush=True)
    node.pause(.4)

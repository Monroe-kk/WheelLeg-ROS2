"""Hybrid gait controller. Physical foot order in the frame of travel is RL RR FL FR."""
import csv, math, os, time
import numpy as np
from std_msgs.msg import Float64MultiArray as Packet
from terrain import grade, STEP, WALL, START, PARK
ORDER=(1,2,0,3)
NAMES=('RL','RR','FL','FR')
DIAG=((1,2),(0,3))

def smooth(t):
    t=max(0.,min(1.,t))
    return t*t*(3-2*t)

def targets(u,step,heights,h0,trot=False,turn=0.):
    # All four feet touch during load transfer. Relative motion of the two
    # diagonal pairs is half a cycle out of phase in the ascent.
    phase=1.70 if trot else 1.72
    j=min(int(u/phase),1 if trot else 3)
    q=u-j*phase
    active=DIAG[j] if trot else (ORDER[j],)
    previous=[i for group in DIAG[:j] for i in group] if trot else ORDER[:j]
    reset=2*phase if trot else 4*phase
    margin=.033
    centers=(0.,0.,step) if trot else (0.,margin,-margin,step+margin,step-margin)
    center=centers[j]+(centers[j+1]-centers[j])*smooth(q/.71)
    if u>=reset:center=centers[-1]+(step-centers[-1])*smooth((u-reset)/.48)
    level=[a+(b-a)*smooth((u-reset/2)/.71) for a,b in heights]
    pitch=-math.asin((level[2]-level[0])/.60)
    sn,cs=math.sin(pitch),math.cos(pitch)
    # Shift the hip centre to keep the elevated sprung mass above stance.
    center-=.071*sn
    # A long correction on a descending step can put the leading hip
    # beyond its reach. Lower both bodies together during weight transfer.
    # Floor heights and wheel paths in the world frame stay unchanged.
    squat=0.
    if not trot and any(b<a-.015 for a,b in heights):
        squat=.022*(smooth(u/.71)-smooth((u-2*phase)/.71))
    coords=[]
    for i,(z0,z1) in enumerate(heights):
        dx=step*int(i in previous)
        z=z1 if i in previous else z0
        if i in active:
            clearance=.022 if abs(z1-z0)>.015 else .032
            peak=max(z0,z1)+clearance
            z=z0+(peak-z0)*smooth((q-.715)/.25)+(z1-peak)*smooth((q-1.35)/.27)
            dx=step*smooth((q-.96)/.39)
        # An incremental change of heading around the midline. The foot
        # moves forward by -y*dYaw relative to the stance contact.
        swing=dx/step
        support=smooth(u/reset)
        dx+=(-.1745 if i%2==0 else .1745)*turn*(swing-support)
        dx+=(-.3 if i<2 else .3)*(1-cs)-center
        dz=z-level[i]-h0[i//2]+squat
        coords.extend([cs*dx-sn*dz,-sn*dx-cs*dz])
    label='+'.join(NAMES[i] for i in active) if u<reset else 'settle'
    return coords,label,center

def wall(node,down=False,robot=1):
    scan=((node.aft if down else node.bow),(node.stern if down else node.landing))[robot]
    a=np.linspace(scan.angle_min,scan.angle_max,len(scan.ranges))
    r=np.asarray(scan.ranges)
    if not np.all(np.isfinite(r)):raise RuntimeError('upper landing out of sight')
    slope,d=np.polyfit(r*np.sin(a),r*np.cos(a),1)
    p=node.inertia[robot][1]
    yaw=math.atan(slope*math.cos(p))
    c=math.cos(p)*math.cos(yaw)
    xl,hl,xr,hr=node.inertia[robot][14:18]
    dx=.5*(xl+xr)-math.tan(p)*(.335+.5*(hl+hr))
    return float(WALL+c*(-d+(-dx if down else dx))),yaw

def rolling(node,x,back=False):
    node.deadline=time.monotonic()+100
    while True:
        node.tick()
        err=(x-wall(node,back)[0])*(-1 if back else 1)
        if err<.002:break
        for peer in (False,True):node.cmd(min(.19,max(.016,1.85*err)),peer=peer)
    node.cmd()
    node.cmd(peer=True)

def phase_increment(t,last,feedback,command,down):
    """Advance at most one 100 Hz setpoint. Hold both axles on stale feedback."""
    dt=min(.010001,max(0.,t-last))
    for i,sample in enumerate(reversed(feedback) if down else feedback):
        # Each IMU packet also contains two encoder-derived leg vectors at 50 Hz.
        # Never skip the transfer phase to catch up with a delayed DDS callback.
        if t-sample[0]>.055:
            return 0.
        for j in (0,2):
            k=4*i+j
            if math.hypot(command[k]-sample[14+j],command[k+1]-sample[15+j])>.019:
                return 0.
    return dt

def walk(node,h,down=False):
    rough=bool(os.getenv('ROUGH'))
    trot=rough and not down
    mode=os.getenv('GAIT_LINK','rigid')
    node.stage='brace'
    rigid=mode!='free'
    node.brace.publish(Packet(data=[float(rigid)]))
    if rigid:node.wait(lambda:node.mech[9],10)
    node.pause(.2)
    if rough:
        node.wait(lambda:node.landing is not None and node.stern is not None,10)
        node.stage='return_approach' if down else 'approach'
        # On descent the rear unit B observes the same wall with its aft laser.
        rolling(node,START+2.10 if down else START,down)
        if mode=='wheels':
            node.stage='wheel_test'
            speed=float(os.getenv('WHEEL_PROBE_SPEED','.18'))
            start=node.mech[0]
            t0=start
            x0=wall(node)[0]
            node.metrics.update(wheel_command=speed,stop='timeout')
            while node.mech[0]<start+10:
                node.tick()
                if node.mech[0]-t0>.65:
                    now_x=wall(node)[0]
                    if now_x-x0<.003 and not os.getenv('SUSTAIN_PROBE'):
                        node.metrics['stop']='range_stall'
                        break
                    x0,t0=now_x,node.mech[0]
                for peer in [False,True]:node.cmd(speed,peer=peer)
            node.cmd()
            node.cmd(peer=True)
            node.pause(.5)
            return False
    log=csv.writer(open(node.root/('descent.csv' if down else 'gait.csv'),'w',buffering=1))
    log.writerow('sim_s,cycle,phase,foot,shift,xRL,hRL,xRR,hRR,xFL,hFL,xFR,hFR'.split(','))
    def send(coords,lock):
        for i,pub in enumerate(node.legs[::-1] if down else node.legs):
            pub.publish(Packet(data=coords[4*i:4*i+4]+[float(lock)]))
    neutral=[0.,h,0.,h,0.,.19,0.,.19]
    coords=neutral
    send(neutral,True)
    node.pause(.35)
    cycles=21 if rough else 1
    if os.getenv('GAIT_PROBE'):cycles=1
    node.metrics.update(gait_link=mode,terrain='stairs' if rough else 'deck',cycles=cycles)
    for n in range(cycles):
        step=STEP
        turn=0.
        heights=[(0.,0.)]*4
        if rough:
            measured,yaw=wall(node,down)
            turn=float(np.clip(-.95*yaw,-.046,.046))
            nominal=START+(21-n if down else n)*STEP
            sign=-1 if down else 1
            # Give uphill landings 8 extra mm of purchase past the lip.
            # Shorten the next shuffle on the same tread by the same amount.
            purchase=.008 if not down and n%2==0 and n<19 else 0.
            # On descent provide extra clearance to the riser behind
            # the tyre as the stance triangle shifts to the next foot.
            if down and n%2==0:purchase=.015
            step=np.clip(STEP+purchase+sign*(nominal-measured),.076,.124)
            heights=[(grade(nominal+j),grade(nominal+j+STEP*sign)) for j in ([0,0,-.6,-.6] if down else [-.6,-.6,0,0])]
            print('down' if down else 'up',n+1,round(measured,4),round(step,4),round(yaw,4),heights[0],heights[-1],flush=True)
        last=node.mech[0]
        u=0.
        node.deadline=time.monotonic()+120
        while True:
            node.tick()
            t=node.mech[0]
            if t<=last:continue
            if not node.mech[7]:raise RuntimeError('retainer released during gait')
            if max(abs(m[1]) for m in node.inertia)>.48:raise RuntimeError('unsafe pitch')
            u+=phase_increment(t,last,node.inertia,coords,down)
            last=t
            coords,foot,center=targets(u,step,heights,[h,.19],trot,turn)
            node.stage=('down_' if down else 'trot_' if trot else 'crawl_')+foot
            send(coords,True)
            log.writerow([t,n+1,u,foot,center,*coords])
            if u>=(3.6 if trot else 7.48):break
    if os.getenv('GAIT_PROBE'):return False
    node.stage="wheel"
    send(neutral,False)
    # Clear the lowest riser before re-enabling independent balance.
    if down:
        end=node.now()+2.35
        while node.now()<end:
            node.tick()
            for peer in (False,True):node.cmd(.14,peer=peer)
        node.cmd()
        node.cmd(peer=True)
        node.pause(.7)
    if rough and not down:
        node.stage='parking'
        rolling(node,PARK)
    node.brace.publish(Packet(data=[0.]))
    node.pause(.85)
    return True

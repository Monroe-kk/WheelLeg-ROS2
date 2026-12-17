"""Quay, stairs and return platform. The route and SDF share a surveyed profile."""
import xml.etree.ElementTree as ET
from math import pi, sin, cos
import random
from detail import box,bar,cyl,carbon,cyan,white,red,steel,gold,blue
EDGE=6.40
N=7
PITCH=.2
RISE=.05
TOP=EDGE+N*PITCH
WALL=11.65
START=EDGE-.083
STEP=.10
# last riser at 7.60. Allow parking and independent turns, behind both axles.
PARK=8.90
def ground(x):
    import numpy as np
    return np.clip(np.floor((x-EDGE)/PITCH)+1,0,N)*RISE

def grade(x):
    return max(0,min(N,int((x-EDGE)//PITCH)+1))*RISE

def course(src):
    scene=ET.fromstring(src)
    w=scene.find('world')
    for m in w.findall('model'):
        if m.get('name')!='witness':w.remove(m)
    w.find('scene/ambient').text='.52 .57 .62 1'
    w.find('scene/background').text='.53 .75 .89 1'
    w.find('gui/camera/pose').text='4.2 -6.6 5.4 0 .6 1.28'
    def panel(name):
        m=ET.SubElement(w,'model',name=name)
        ET.SubElement(m,'static').text='true'
        return ET.SubElement(m,'link',name='steelwork')
    l=panel('quay')
    def solid(name,x,y,z,a,b,c,color):
        box(l,x,y,z,a,b,c,color)
        l.append(ET.fromstring(f'<collision name="{name}"><pose>{x} {y} {z} 0 0 0</pose><geometry><box><size>{a} {b} {c}</size></box></geometry></collision>'))
    solid('concrete',4.8,0,-.11,13.8,8.4,.22,'879093')
    solid('end',WALL+.06,0,1.05,.12,8.4,2.10,'657882')
    solid('west',-2.05,0,.55,.1,8.4,1.1,'637781')
    for s in (-1,1):
        solid('parapet'+str(s),4.8,4.05*s,.38,13.65,.1,.76,'506877')
        solid('curb'+str(s),8.94,1.38*s,.245,5.55,.09,.49,blue)
    for n in range(N):
        x=EDGE+(n+.5)*PITCH
        z=RISE*(n+1)
        solid(f'step_{n+1:02}',x,0,z/2,PITCH,2.66,z,'536879' if n%2 else '78888d')
        box(l,x-.09,0,z+.0006,.018,2.652,.0012,gold)
        box(l,x-.1005,0,z-.009,.001,2.652,.016,gold)
        for j in range(5):box(l,x-.053+j*.031,0,z+.0006,.008,2.56,.001,carbon)
        for s in [-1,1]:
            for k in (-.05,.05):cyl(l,x+k,s*1.284,z+.001,.009,.003,white)
    solid('upper',(TOP+WALL)/2,0,N*RISE/2,WALL-TOP,2.66,N*RISE,'697e82')
    if not __import__('os').getenv('LIGHT_TEST'):decorate(panel,solid)
    return ET.tostring(scene,encoding='unicode')

def decorate(panel,solid):
    l=panel('cargo')
    for i,(x,y,w,d,h,c) in enumerate([
            (1.05,.35,.74,2.98,1.16,'9e4533'),(3.03,-2.34,.78,3.33,1.47,'126677'),
            (3.21,1.54,1.23,.87,.96,'d08a3c'),(-1.38,-1.24,1.1,1.43,.76,'425772'),
            (-1.38,2.65,.86,2.44,1.31,'44766f'),(5.71,3.22,1.18,1.44,1.12,'8a4735'),
            (4.65,-2.62,1.64,.88,.91,'ad7134'),(.39,-3.55,1.84,.74,.81,'455871')]):
        solid('freight'+str(i),x,y,h/2,w,d,h,c)
        for s in [-1,1]:
            for z in [.035,h-.035]:box(l,x+s*w/2,y,z,.038,d,.07,carbon)
            for k in range(round(d/.15)):
                box(l,x+s*w/2,y-d/2+.078+.15*k,h/2,.038,.06,h-.14,c)
            for j in [-1,1]:
                box(l,x+j*(w/2-.02),y+s*d/2,h/2,.06,.05,h,carbon)
                box(l,x+j*w*.225,y+s*(d/2+.014),h/2,w*.42,.024,h-.094,c)
                cyl(l,x+j*w*.225,y+s*(d/2+.04),h/2,.012,h*.92,steel)
                box(l,x+j*w*.225,y+s*(d/2+.052),h*.36,.145,.018,.026,steel)
            box(l,x+s*(w/2+.022),y+d*.29,h*.73,.01,.29,.15,white)
            for j in range(3):box(l,x+s*(w/2+.028),y+d*.29,h*.77-j*.038,.006,.19-j*.04,.018,carbon)
    for i,(x,y) in enumerate([(-1.55,.42),(1.85,3.63),(5.48,-1.62),(5.96,1.79),(3.97,3.65),(-1,-3.31)]):
        solid('bollard'+str(i),x,y,.31,.30,.30,.62,carbon)
        for z in [.15,.42]:box(l,x,y,z,.31,.31,.084,gold)
        cyl(l,x,y,.638,.228,.044,steel)
    seaside(panel,solid)

def seaside(panel,solid):
    rng=random.Random(172025)
    l=panel('surface')
    for i in range(9):
        box(l,-.75+1.41*i,0,.0004,.009,8.1,.0007,'535d60')
    for i in range(-3,4):
        box(l,4.8,i*1.12+.57,.0004,13.6,.009,.0007,'535d60')
    for y in [-.91,.91]:
        box(l,4.83,y,.001,2.79,.046,.0012,gold)
        box(l,9.67,y,.351,3.65,.046,.0012,white)
        for i in range(11):
            box(l,8.54+i*.112,y*.88,.351,.046,.127,.0016,gold,(0,0,.5*y))
        for i in range(5):
            box(l,4.07+i*.46,.125*y,.001,.16,.023,.002,'ece8c8',(0,0,-.6*y))
    for x,y,w,d in [(1.05,-1.4,1.2,.05),(1.57,.25,.05,2.9),(2.42,-1.47,.05,2.1),(2.99,-.42,1.16,.05)]:
        box(l,x,y,.001,w,d,.001,white)
    for j in range(15):
        box(l,-1.35+j*.48,-2.82,.001,.29,.04,.001,white)
    for x,y in [(4.21,1.75),(-.9,1.54),(1.34,-2.67),(6.72,-2.11)]:
        box(l,x,y,.001,.77,.34,.002,carbon)
        for i in range(18):box(l,x-.34+i*.04,y,.003,.019,.31,.004,steel)
    # Small aggregate is cosmetic. Larger outcrops have independent contact boxes.
    for k,(cx,cy) in enumerate([(-.79,-.21),(.64,-1.54),(2.53,.93),(3.93,-1.22),
                 (5.9,.87),(7.19,2.51),(8.11,-2.36),(3.29,3.31),(-.88,3.58)]):
        for j in range(17):
            x=cx+rng.gauss(0,.24)
            y=cy+rng.gauss(0,.155)
            r=rng.uniform(.009,.05)
            c=rng.choice(['514f47','aaa694','717277','697575','827769'])
            box(l,x,y,.155*r,1.8*r,1.31*r,.68*r,c,(rng.uniform(-.28,.28),rng.uniform(-.31,.31),rng.random()*pi))
        if k in (0,4,5,6,7):
            solid('rock'+str(k),cx,cy,.031,.18,.122,.062,'706e66')
            box(l,cx,cy,.04,.182,.134,.063,'827d70',(.17,.28,.51))
    for s in (-1,1):
        y=s*1.38
        for z in [.55,.78]:cyl(l,8.93,y,z,.019,5.54,gold,'x')
        for j in range(9):
            x=6.22+j*.67
            cyl(l,x,y,.628,.022,.32,gold)
            box(l,x,y,.49,.09,.12,.035,carbon)
            box(l,x,y*.957,.335,.17,.025,.13,white)
        for j in range(14):
            x=-1.76+j
            box(l,x,4*s,.78,.87,.12,.08,gold if j%2 else carbon)
            cyl(l,x,4*s,.926,.026,.33,steel)
        cyl(l,4.8,4*s,1.08,.021,13.59,white,'x')
    for j in range(27):box(l,11.634,-3.95+j*.303,1.04,.031,.074,2.08,'4b626c')
    for z in [.52,1.92]:box(l,11.6,0,z,.072,8.19,.084,gold)
    for s in (-1,1):
        for j in range(5):
            box(l,11.594,s*(.62+j*.14),1.24,.052,.068,.26,white,(s*.54,0,0))
    # Open sea, offshore breakwater, pilot boat and a lattice port crane.
    l=panel('harbour')
    box(l,4,0,-.53,124,128,.18,'246882')
    for i in range(135):
        x,y=rng.uniform(-16,24),rng.uniform(4.46,24)
        box(l,x,y,-.437,rng.uniform(.08,1.3),rng.uniform(.02,.09),.013,rng.choice(['38899b','619ba1','c5ddd5']),(0,0,rng.uniform(-.1,.1)))
    for j in range(21):
        box(l,-26+3*j,30,-.19,3.58,6,rng.uniform(2,7),'678791',(.13,rng.uniform(-.66,.66),.15))
    for x,y in [(-4,9),(17,14)]:
        cyl(l,x,y,.04,1.39,1.7,'586975')
        for j in range(7):cyl(l,x,y,1.08+j*.44,.56-.025*j,.45,white if j%2==0 else red)
        cyl(l,x,y,4.22,.67,.16,carbon)
        cyl(l,x,y,4.54,.43,.54,gold)
        cyl(l,x,y,4.89,.65,.21,red)
    for z,w,d,h,c in [(-.18,7.5,2.1,.59,red),(.34,7.93,2.25,.55,blue),(.66,7.99,2.32,.16,carbon),(.85,7.55,2.1,.28,white)]:
        box(l,3.4,9,z,w,d,h,c)
    for j in range(2):
        box(l,4.74,9,1.38+j*.77,3.37-j*.88,1.89-j*.33,.78,white)
        box(l,4.74,9,1.78+j*.77,3.54-j*.88,2.1-j*.33,.096,red)
        for k in range(5):box(l,3.6+j*.23+k*(.56-j*.1),8.03+j*.165,1.45+j*.77,.36,.07,.32,blue)
    cyl(l,4.87,9,3.21,.044,1.38,carbon)
    box(l,4.87,9,3.7,1.28,.085,.16,white)
    for j in range(7):cyl(l,.35+.38*j,8.26,1.08,.132,.19,carbon,'y')
    for y in [5.06,6.27]:
        for x in [8.83,11.1]:
            box(l,x,y,.08,.64,.81,1.68,'536170')
            bar(l,y,(x,.92),(9.92,4.32),.275,.24,'e97529')
        box(l,9.93,y,4.13,3.36,.32,.38,'e97529')
        for z in [4.72,5.43]:bar(l,y,(2,z),(12,z+1.1),.132,.113,'e97529')
        for i in range(20):
            bar(l,y,(2+i*.5,4.72+.055*i+.71*(i%2)),(2.5+i*.5,4.775+.055*i+.71*(1-i%2)),.065,.08,'ea8b30')
        bar(l,y,(2.3,5.52),(9.9,8.26),.033,.034,carbon)
        bar(l,y,(11.92,6.61),(9.9,8.26),.034,.034,carbon)
        bar(l,y,(9.9,8.26),(9.9,4.35),.19,.17,'e97529')
        for x in [6.26,6.85]:cyl(l,x,y,3.92,.016,2.44,carbon)
    box(l,6.55,5.67,2.69,1,1.43,.29,gold)
    box(l,10,5.66,4.45,3.31,1.62,.31,white)
    box(l,8.86,5.18,4.92,1.16,1.51,.66,blue)
    box(l,8.86,5.18,5.28,1.24,1.58,.13,white)

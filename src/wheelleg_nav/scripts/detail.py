"""Parametric simulation geometry, visually reconstructed from the 17 assembly reference.
Units metres. Decorations are non-colliding; collision proxies live in scene.py."""
import xml.etree.ElementTree as ET
from math import pi, atan2, cos, sin, hypot
from itertools import count
ids=count()
carbon='202934'
steel='8c9da6'
white='d6e1de'
black='0b1620'
gold='f8ac24'
cyan='13b5c3'
blue='224561'
red='c34028'
def part(link,p,geom,c,r=(0,0,0)):
    col=' '.join(str(int(c[i:i+2],16)/255) for i in (0,2,4))
    pose=' '.join(f'{x:.6g}' for x in (*p,*r))
    link.append(ET.fromstring(f"""<visual name="part{next(ids)}"><pose>{pose}</pose>
    <geometry>{geom}</geometry><material><ambient>{col} 1</ambient><diffuse>{col} 1</diffuse>
    <specular>.18 .2 .23 1</specular></material></visual>"""))

def box(l,x,y,z,w,d,h,c,r=(0,0,0)):
    part(l,(x,y,z),f'<box><size>{w} {d} {h}</size></box>',c,r)

def cyl(l,x,y,z,r,h,c,axis='z'):
    rot={'x':(0,pi/2,0),'y':(pi/2,0,0),'z':(0,0,0)}
    part(l,(x,y,z),f'<cylinder><radius>{r}</radius><length>{h}</length></cylinder>',c,rot[axis])

def bar(l,y,a,b,width,depth,c):
    dx,dz=b[0]-a[0],b[1]-a[1]
    box(l,(a[0]+b[0])/2,y,(a[1]+b[1])/2,hypot(dx,dz),depth,width,c,(0,-atan2(dz,dx),0))

def ring(l,x,z,r,width,depth,c,n=12):
    for i in range(n):
        t=2*pi*i/n
        box(l,x,r*cos(t),z+r*sin(t),depth,width,2*r*1.01*__import__('math').tan(pi/n),c,(t,0,0))

def vehicle_shapes(sdf,second):
    body=sdf.find('model/link')
    trim=gold if not second else cyan
    for link in sdf.findall('model/link'):
        for old in link.findall('visual'):
            link.remove(old)
    box(body,0,0,.313,.292,.209,.127,carbon)
    for z in (.247,.38):
        box(body,0,0,z,.305,.218,.009,steel)
    box(body,0,0,.368,.298,.215,.009,trim)
    for s,name in [(-1,'r'),(1,'l')]:
        wheel=sdf.find(f"model/link[@name='wheel{name}']")
        cyl(wheel,0,0,0,.065,.044,black,'y')
        cyl(wheel,0,s*.021,0,.055,.004,steel,'y')
        cyl(wheel,0,s*.024,0,.048,.003,carbon,'y')
        for i in range(6):
            box(wheel,0,s*.026,0,.101,.005,.006,white,(0,pi*i/6,0))
        cyl(wheel,0,s*.028,0,.022,.009,trim,'y')
        cyl(wheel,0,s*.035,0,.012,.01,steel,'y')
        cyl(wheel,0,-s*.036,0,.039,.035,carbon,'y')
        box(body,0,s*.109,.312,.285,.011,.1,'394452')
        for j in range(8):
            box(body,-.028+j*.008,s*.116,.334,.004,.004,.034,black,(0,-.3,0))
        for x in (-.129,.129):
            for z in (.267,.351):
                cyl(body,x,s*.117,z,.004,.008,white,'y')
        # Antennas, sensor gantry, heat sink fins
        cyl(body,-.11,s*.083,.487,.003,.205,steel)
        cyl(body,-.11,s*.083,.393,.007,.028,black)
        for x in [-.06,.02]:
            box(body,x,s*.042,.411,.01,.012,.056,carbon)
        bar(body,s*.042,(-.06,.39),(.02,.435),.007,.01,steel)
        for i in range(10):
            box(body,-.073+i*.011,s*.058,.476,.005,.008,.061,carbon)
    box(body,-.02,0,.477,.126,.11,.08,steel)
    box(body,.044,0,.477,.006,.098,.066,black)
    box(body,.048,0,.477,.004,.08,.038,'155266')
    for y in [-.05,.05]:
        box(body,.115,y,.395,.031,.019,.028,steel)
    box(body,.116,0,.423,.054,.188,.035,carbon)
    for y in [-.068,.068]:
        cyl(body,.144,y,.423,.014,.012,black,'x')
        cyl(body,.151,y,.423,.01,.004,cyan,'x')

def coupling(sdf,second,z):
    # All spherical joint axes meet at the same centre. ODE closes the
    # second and third branch directly on the shared output link.
    model=sdf.find('model')
    body=model.find('link')
    def link(name,x,y,z,m,I):
        el=ET.fromstring(f"""<link name="{name}"><pose>{x} {y} {z} 0 0 0</pose>
        <inertial><mass>{m}</mass><inertia><ixx>{I}</ixx><iyy>{I}</iyy><izz>{I}</izz>
        <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial></link>""")
        model.append(el)
        return el
    def joint(name,parent,child,axis,slider=False):
        kind='prismatic' if slider else 'revolute'
        lo,hi=(0,.024) if slider else (-1.2,1.2)
        model.append(ET.fromstring(f"""<joint name="{name}" type="{kind}"><parent>{parent}</parent>
        <child>{child}</child><axis><xyz>{' '.join(map(str,axis))}</xyz>
        <limit><lower>{lo}</lower><upper>{hi}</upper></limit></axis></joint>"""))
    if second:
        cyl(body,-.19,0,z,.054,.075,steel,'x')
        # Additional rigid travel stop beyond the spring capture envelope.
        body.append(ET.fromstring(f'<collision name="socket_end"><pose>-.232 0 {z} 0 0 0</pose><geometry><box><size>.012 .094 .094</size></box></geometry></collision>'))
        cyl(body,-.232,0,z,.047,.012,carbon,'x')
        ring(body,-.26,z,.05,.009,.07,carbon)
        ring(body,-.278,z,.054,.007,.008,cyan)
        for i in range(3):
            a=i*2*pi/3
            c,d=cos(a),sin(a)
            claw=link(f'claw{i}',-.30,0,z,.0006,.000003)
            joint(f'spring{i}','base_footprint',f'claw{i}',(0,c,d),True)
            box(claw,.016,.041*c,.041*d,.046,.009,.014,steel,(a,0,0))
            box(claw,0,.033*c,.033*d,.007,.024,.014,cyan,(a,0,0))
            for k in range(5):
                r=.048+k*.003
                box(body,-.277,r*c,z+r*d,.011,.0016,.013,gold,(a,0,0))
        body.find('inertial/pose').text='.000168 0 .321 0 0 0'
        return
    body.find('inertial/pose').text='-.00599 0 .321 0 0 0'
    cyl(body,.177,0,z,.048,.059,steel,'x')
    ring(body,.198,z,.051,.009,.014,carbon)
    tool=link('tool',.214,0,z,.03,.00025)
    tool.append(ET.fromstring('<collision name="nose"><pose>.110 0 0 0 0 0</pose><geometry><sphere><radius>.006</radius></sphere></geometry></collision>'))
    cyl(tool,.063,0,0,.014,.061,steel,'x')
    cyl(tool,.087,0,0,.032,.006,gold,'x')
    for i in range(9):
        cyl(tool,.091+.0029*i,0,0,.031-.0034*i,.003,steel,'x')
    for i in range(3):
        a=i*2*pi/3
        c,d=cos(a),sin(a)
        arm=link(f'lower{i}',.214,0,z,.01,.000085)
        top=link(f'upper{i}',.214,0,z,.01,.000085)
        joint(f'motor{i}','base_footprint',f'lower{i}',(1,0,0))
        joint(f'elbow{i}',f'lower{i}',f'upper{i}',(.5,.8660254*c,.8660254*d))
        joint(f'wrist{i}',f'upper{i}','tool',(0,-d,c))
        box(arm,.015,.027*c,.027*d,.025,.058,.011,carbon,(a,0,0))
        cyl(arm,.030,.052*c,.052*d,.009,.013,gold,'x')
        box(top,.036,.052*c,.052*d,.012,.012,.09,white,(a,0,0))
        box(top,.036,.026*c-.04*d,.026*d+.04*c,.012,.062,.009,white,(a,0,0))
        box(top,.018,-.04*d,.04*c,.044,.012,.009,steel,(a,0,0))
        box(tool,0,-.02*d,.02*c,.01,.01,.045,carbon,(a,0,0))
        box(tool,.018,0,0,.041,.014,.014,steel,(a,0,0))
        u=a-.524
        box(tool,.086,.029*cos(u),.029*sin(u),.009,.007,.007,black,(u,0,0))
def engine_room(xml):
    scene=ET.fromstring(xml)
    world=scene.find('world')
    fittings=ET.SubElement(world,'model',name='shipyard')
    l=ET.SubElement(fittings,'link',name='fittings')
    ET.SubElement(fittings,'static').text='true'
    # Seams, edge lines, recessed service trenches.
    for i in range(9):
        box(l,i-1.5,0,.0006,.009,6,.001,'354956')
    for j in range(-2,3):
        box(l,2.5,j,.0007,8,.008,.001,'354956')
    for s in [-1,1]:
        box(l,2.5,s*1.94,.0015,7.9,.118,.002,carbon)
        for i in range(65):
            box(l,-1.35+.12*i,s*1.94,.003,.073,.105,.002,steel)
        # Longitudinal supply, return and fire lines on the bulkheads.
        for z,r,c in [(1.59,.06,steel),(1.42,.042,red),(1.74,.048,'14899b')]:
            cyl(l,2.5,2.85*s,z,r,7.96,c,'x')
            for i in range(6):
                cyl(l,-1+1.4*i,2.85*s,z,r+.012,.065,carbon,'x')
        for i in range(6):
            x=-1.3+1.47*i
            box(l,x,s*2.95,1.15,.106,.10,2.30,blue)
            box(l,x,s*2.91,1.96,.18,.13,.33,steel)
            box(l,x,s*2.831,1.96,.112,.036,.27,'e8ffff')
    for i in range(5):
        x=-.92+i*1.72
        box(l,x,0,2.35,.13,6,.16,blue)
        for y in [-1.35,1.35]:
            box(l,x,y,2.251,.105,1.7,.046,'dbfcff')
    # Inspection hatch on the far wall.
    for x in [-1.47,6.4]:
        direction=1 if x<0 else -1
        box(l,x,0,1,.09,1.48,2,blue)
        box(l,x+direction*.052,0,.98,.03,1.23,1.81,'69848e')
        cyl(l,x+direction*.08,0,1.44,.26,.04,steel,'x')
        cyl(l,x+direction*.11,0,1.44,.22,.045,'153246','x')
        ring(l,x+direction*.13,.89,.176,.024,.03,red,16)
        for t in [0,pi/3,2*pi/3]:
            box(l,x+direction*.13,0,.89,.032,.35,.019,red,(t,0,0))
        for y in [-.64,.64]:
            for z in [.43,1.08,1.66]:
                box(l,x+direction*.09,y,z,.14,.15,.075,steel)
    # Motor skid, pressure vessels, flange rings and instruments.
    for y in [-.37,.47]:
        cyl(l,2.35,y,1.4,.246,1.15,'117a87','x')
        for i in range(10):
            cyl(l,2.15+.064*i,y,1.4,.26,.021,'105765','x')
        for x in [1.77,2.95]:
            cyl(l,x,y,1.4,.28,.054,steel,'x')
            cyl(l,x,y,1.4,.19,.081,carbon,'x')
            for i in range(8):
                cyl(l,x,y+.225*cos(i*pi/4),1.4+.225*sin(i*pi/4),.015,.08,carbon,'x')
        for x in [1.97,2.73]:
            box(l,x,y,1.22,.16,.55,.21,blue)
        cyl(l,2.03,y,1.82,.06,.49,'b4612b')
        cyl(l,2.03,y,1.92,.09,.04,steel)
        cyl(l,2.03,y,2.04,.093,.036,red)
    cyl(l,2.03,.05,2.07,.06,1.04,'b4612b','y')
    for x in [1.65,3.05]:
        for y in [-.48,.05,.58]:
            cyl(l,x,y,.72,.111,.075,steel,'x')
            cyl(l,x,y,.72,.09,.084,white,'x')
            box(l,x,y,.73,.094,.115,.01,red,(.65,0,0))
        for k in range(8):
            box(l,x,.05,.19+.032*k,.062,1.14,.016,steel)
    for cx,cy,w,d in [(.45,2.68,1.3,.64),(4.65,-2.55,1.1,.9),(-.98,-2.55,1,.9),(5.9,2.45,1.2,1.1)]:
        y=cy-(d/2+.014)*(1 if cy>0 else -1)
        for i in [-1,1]:
            x=cx+i*w*.235
            box(l,x,y,.37,w*.44,.03,.61,'557684')
            for j in range(5):
                box(l,x,y,.16+.044*j,w*.31,.04,.016,carbon)
            for j,c in enumerate([red,'57ebac',gold]):
                cyl(l,x-.09+.09*j,y,.574,.024,.05,c,'y')
    # Physical cylindrical tanks and short transverse partitions, visible in /scan.
    for i,(x,y) in enumerate([(-1.08,1.33),(3.38,2.56),(1.54,-2.59),(6.08,-1.93)]):
        cyl(l,x,y,.81,.279,1.62,'547e8a')
        for z in [.1,.36,1.29,1.57]:
            cyl(l,x,y,z,.296,.056,steel)
        cyl(l,x,y,1.7,.093,.17,carbon)
        cyl(l,x,y,1.79,.148,.034,red)
        l.append(ET.fromstring(f'<collision name="tank{i}"><pose>{x} {y} .81 0 0 0</pose><geometry><cylinder><radius>.296</radius><length>1.62</length></cylinder></geometry></collision>'))
    for s in [-1,1]:
        for i in range(11):
            box(l,1.66+i*.135,.05+s*.9,.004,.064,.144,.004,gold,(0,0,.52))
        for x in [1.76,2.96]:
            cyl(l,x,.05+s*.85,.59,.022,1.18,gold)
        for z in [.52,1.16]:
            cyl(l,2.36,.05+s*.85,z,.023,1.2,gold,'x')
    return ET.tostring(scene,encoding='unicode')

def moving_legs(sdf):
    """ICMA Fig.4. Local variables E=D, F=B and W=vector DE. The fourth pin is C."""
    from math import acos
    model=sdf.find('model')
    base=model.find('link')
    base.remove(base.findall('collision')[1])
    a,b,c,h=.154,.086,.144,.19
    t=acos((h*h+a*a-c*c)/(2*h*a))
    E=(-a*sin(t),-a*cos(t))
    W=(-E[0],-h-E[1])
    # AB = -R(-20 deg) DE * 86/144, BC = AD. DE is rigidly attached to DC.
    alpha=pi/9
    F=(-b/c*(cos(alpha)*W[0]+sin(alpha)*W[1]),
       -b/c*(-sin(alpha)*W[0]+cos(alpha)*W[1]))
    for side,s in [('l',1),('r',-1)]:
        # A finite-width tyre supported on both shoulders (two ODE spheres).
        import copy
        wheel=model.find(f"link[@name='wheel{side}']")
        shoulder=wheel.find('collision')
        center=copy.deepcopy(shoulder)
        center.set('name','crown_'+side)
        wheel.append(center)
        shoulder.find('geometry/sphere/radius').text='.06465'
        shoulder.find('pose').text='0 -.022 0 0 0 0'
        other=copy.deepcopy(shoulder)
        other.set('name','shoulder_'+side)
        other.find('pose').text='0 .022 0 0 0 0'
        wheel.append(other)
        y=.142*s
        cyl(base,0,.126*s,.255,.034,.047,carbon,'y')
        cyl(base,0,.155*s,.255,.021,.015,steel,'y')
        def link(name,p,v,off):
            u=ET.fromstring(f"""<link name="{side}_{name}"><pose>{p[0]} {y} {.255+p[1]} 0 0 0</pose>
              <inertial><pose>{v[0]/2} 0 {v[1]/2} 0 0 0</pose><mass>.036</mass>
              <inertia><ixx>.00014</ixx><iyy>.00016</iyy><izz>.00014</izz></inertia></inertial></link>""")
            model.append(u)
            bar(u,off*s,(0,0),v,.023,.009,carbon)
            bar(u,(off+.005)*s,(0,0),v,.010,.002,'5e7484')
            if name=='shank':
                bar(u,off*s,(0,0),F,.024,.010,carbon)
                bar(u,(off+.006)*s,(0,0),F,.009,.002,steel)
                for k in range(4):
                    x,z=v[0]*(.18+k*.17),v[1]*(.18+k*.17)
                    cyl(u,x,(off+.007)*s,z,.004,.002,black,'y')
            if name=='upper':
                bar(u,(off+.003)*s,(.017,.005),(v[0]+.025,v[1]+.008),.011,.009,carbon)
                bar(u,(off+.003)*s,(v[0]+.025,v[1]+.008),v,.012,.010,carbon)
            for x,z in [(0,0),v]:
                cyl(u,x,off*s,z,.015,.012,carbon,'y')
                cyl(u,x,(off+.007)*s,z,.009,.004,steel,'y')
                cyl(u,x,(off+.010)*s,z,.004,.004,gold,'y')
        def hinge(name,parent,child,o=(0,0)):
            parent=side+'_'+parent if parent else 'base_footprint'
            model.append(ET.fromstring(f"""<joint name="{side}_{name}" type="revolute">
            <pose>{o[0]} 0 {o[1]} 0 0 0</pose><parent>{parent}</parent><child>{side}_{child}</child>
            <axis><xyz>0 1 0</xyz><limit><lower>-2.4</lower><upper>2.4</upper></limit></axis></joint>"""))
        link('upper',(0,0),E,0)
        link('rocker',(0,0),F,-.013)
        link('shank',E,W,-.013)
        link('tie',F,E,0)
        hinge('theta',None,'upper')
        hinge('beta',None,'rocker')
        hinge('knee','upper','shank')
        hinge('pin','rocker','tie')
        hinge('loop','shank','tie',E)
        model.find(f"joint[@name='wheel{side}_drive']/parent").text=side+'_shank'

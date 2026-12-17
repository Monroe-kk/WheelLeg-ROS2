"""Render an accelerated film from Gazebo wheel, encoder, latch and chassis logs.
Requires VTK 9, Noto CJK and an ffmpeg binary with libx264. No ROS graph needed.
"""
import sys, os, csv, math, subprocess, shutil
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import vtk
from vtk.util.numpy_support import vtk_to_numpy
from PIL import Image,ImageDraw,ImageFont
from showcase import vec,transform_leg
from film_timing import STAGES, FPS, MAP_SPEED, NAV_SPEED
import json,yaml
from scipy.spatial.transform import Rotation
root=Path(sys.argv[1])
quick='--preview' in sys.argv
live='--live' in sys.argv
W,H,fps=(896,504,12) if quick else (1280,720,FPS)
r=vtk.vtkRenderer()
window=vtk.vtkRenderWindow()
window.SetOffScreenRendering(1)
window.SetSize(W,H)
window.SetMultiSamples(0)
window.AddRenderer(r)
r.SetBackground(.46,.69,.84)
r.SetUseFXAA(True)
cam=r.GetActiveCamera()
cam.SetViewUp(0,0,1)
cam.SetClippingRange(.04,19)
cam.SetViewAngle(35)
light=vtk.vtkLightKit()
light.SetKeyLightIntensity(.91)
light.SetKeyToFillRatio(2.3)
light.AddLightsToRenderer(r)
capture=vtk.vtkWindowToImageFilter()
capture.SetInput(window)
capture.ReadFrontBufferOff()
capture.ShouldRerenderOff()
def build(link,static=False):
    merge=vtk.vtkAppendPolyData()
    for v in link.findall('visual'):
        x,y,z,a,b,h=vec(v,'pose')
        # Cut the near rail only, so the camera can track the wheel centres.
        if static and (y<-1.10 and z>.04 or x<3 or y>7.5):continue
        tr=vtk.vtkTransform()
        tr.Translate(x,y,z)
        tr.RotateZ(math.degrees(h));tr.RotateY(math.degrees(b));tr.RotateX(math.degrees(a))
        if v.find('geometry/box') is not None:
            s=vtk.vtkCubeSource()
            tr.Scale(*vec(v,'geometry/box/size'))
        else:
            s=vtk.vtkCylinderSource()
            s.SetResolution(24)
            s.SetRadius(float(v.findtext('geometry/cylinder/radius')))
            s.SetHeight(float(v.findtext('geometry/cylinder/length')))
            tr.RotateX(90)
        f=vtk.vtkTransformPolyDataFilter()
        f.SetInputConnection(s.GetOutputPort())
        f.SetTransform(tr);f.Update()
        poly=f.GetOutput()
        cs=vtk.vtkUnsignedCharArray()
        cs.SetNumberOfComponents(3)
        cs.SetNumberOfTuples(poly.GetNumberOfPoints())
        for j,c in enumerate(vec(v,'material/ambient')[:3]):cs.FillComponent(j,int(255*c))
        poly.GetPointData().SetScalars(cs)
        merge.AddInputData(poly)
    if not merge.GetNumberOfInputConnections(0):return
    merge.Update()
    mapper=vtk.vtkPolyDataMapper()
    mapper.SetInputData(merge.GetOutput())
    actor=vtk.vtkActor();actor.SetMapper(mapper)
    prop=actor.GetProperty()
    prop.SetAmbient(.225);prop.SetDiffuse(.78);prop.SetSpecular(.17);prop.SetSpecularPower(27)
    r.AddActor(actor)
    return actor
for link in ET.parse(root/'deck.world').findall('.//link'):build(link,True)
def samples(file):
    with (root/file).open() as f:
        fields=f.readline().strip().split(',')
        return np.loadtxt((r for r in f if r.endswith('\n')),delimiter=',',dtype=[(key,'f8') for key in fields])
mechanism=samples('mechanism.csv')
robots=[]
for n in ('survey','peer'):
    data=samples('nav/'+n+'_lqr.csv')
    dt=np.diff(data['sim_s'],prepend=data['sim_s'][0])
    spins={s:np.cumsum(dt*data['enc'+s]) for s in ['L','R']}
    rig=[(l,build(l)) for l in ET.parse(root/(n+'.sdf')).findall('.//link')]
    robots.append((data,spins,rig))
stages=list(csv.DictReader(open(root/'ground_truth.csv')))
def refresh():
    global stages,mechanism
    stages=list(csv.DictReader(open(root/'ground_truth.csv')))
    mechanism=samples('mechanism.csv')
    for j,n in enumerate(('survey','peer')):
        data=samples('nav/'+n+'_lqr.csv')
        dt=np.diff(data['sim_s'],prepend=data['sim_s'][0])
        spins={s:np.cumsum(dt*data['enc'+s]) for s in ['L','R']}
        robots[j]=(data,spins,robots[j][2])
def start(key):
    return next(float(v['sim_s']) for v in stages if v['stage'].startswith(key))
def place(t):
    m=mechanism[min(len(mechanism)-1,mechanism['time'].searchsorted(t))]
    centers=[]
    for index,(a,spins,links) in enumerate(robots):
        i=min(len(a)-1,a['sim_s'].searchsorted(t))
        state=a[i]
        p=tuple(state[k] for k in ('bx','by','z'))
        centers.append(p)
        for link,actor in links:
            if actor is None:continue
            tr=vtk.vtkTransform()
            tr.Translate(*p)
            tr.RotateZ(math.degrees(state['yaw']))
            tr.RotateY(math.degrees(state['true_pitch']))
            tr.RotateX(math.degrees(state['roll']))
            transform_leg(tr,link,state)
            key=link.get('name')
            if key in ('wheell','wheelr'):
                tr.RotateY(math.degrees(spins[key[-1].upper()][i]+state['true_pitch']))
            if key=='tool' and index==m['reverse']:
                tr.RotateZ(math.degrees(m['yaw']))
                tr.RotateY(math.degrees(m['pitch']))
                tr.RotateX(math.degrees(m['roll']))
            if key.startswith(('lower','upper')) and index==m['reverse']:
                j=int(key[-1])
                q=m['q'+str(j+1)]
                tr.RotateX(math.degrees(q))
                if key.startswith('upper'):
                    # The wrist axis is shared by the distal bar and the tool.
                    # Resolve the elbow angle in the lower bar frame.
                    a=j*2*math.pi/3
                    axis=np.array([.5,math.sqrt(.75)*math.cos(a),math.sqrt(.75)*math.sin(a)])
                    v=np.array([0,-math.sin(a),math.cos(a)])
                    R=Rotation.from_euler('xyz',[m['roll'],m['pitch'],m['yaw']])
                    w=Rotation.from_rotvec([-q,0,0]).apply(R.apply(v))
                    elbow=math.atan2(axis@np.cross(v,w),v@w)
                    tr.RotateWXYZ(math.degrees(elbow),*axis)
            if key.startswith('claw') and index!=m['reverse']:
                j=int(key[-1])
                d=m['j'+str(j+1)]
                tr.Translate(0,d*math.cos(j*2*math.pi/3),d*math.sin(j*2*math.pi/3))
            actor.SetUserTransform(tr)
    return np.mean(centers,axis=0),m
font='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
big=ImageFont.truetype(font,int(.024*W),index=2)
small=ImageFont.truetype(font,int(.015*W),index=2)
def frame(t,k,title,speed):
    (x,y,z),m=place(t)
    sign=-1 if k>=4 else 1
    a,b,c=[(.50,1.93,.99),(.58,1.65,.82),(.42,1.62,.66),(.33,2.19,1.86),(.54,1.87,.91),(.31,1.66,.75),(.48,2.02,1.01)][k]
    cam.SetPosition(x+sign*a,y-b,z+c)
    cam.SetFocalPoint(x,y,z+.25)
    window.Render()
    capture.Modified();capture.Update()
    pix=vtk_to_numpy(capture.GetOutput().GetPointData().GetScalars()).reshape(H,W,3)
    frame=Image.fromarray(pix[::-1])
    draw=ImageDraw.Draw(frame,'RGBA')
    draw.rectangle((0,0,W,.093*H),fill=(11,27,44,220))
    draw.text((.026*W,.044*H),title,anchor='lm',font=big,fill='white')
    draw.text((.976*W,.046*H),f'Gazebo   /   {t:05.1f} s     {speed:g}×',anchor='rm',font=small,fill='#c0e6e4')
    status=('锁紧 · 四足迈步' if k in (2,5) else '锁紧 · 联合行驶') if m['braced'] else ('卡扣闭合' if m['linked'] else '独立平衡')
    draw.rectangle((0,.93*H,W,H),fill=(11,27,44,212))
    draw.text((.026*W,.961*H),'哈尔滨工程大学   /   康纭瑞       ·       仿真记录重建    '+status,anchor='lm',font=small,fill='#ebf4f9')
    draw.text((.974*W,.961*H),'A 机  黄色      B 机  青色',anchor='rm',font=small,fill='#ffdb86')
    return frame
def navigation(writer):
    import bisect
    grid=yaml.safe_load((root/'deck.yaml').read_text())
    origin=grid['origin']
    bg=Image.open(root/'deck.pgm').convert('L')
    from PIL import ImageOps
    bg=ImageOps.colorize(bg,black='#143147',mid='#aac0ca',white='#f7f8f4',midpoint=205)
    route=json.loads((root/'plans.json').read_text())
    scale=min(720/bg.width,500/bg.height)
    ww,hh=round(bg.width*scale),round(bg.height*scale)
    bg=bg.resize((ww,hh),Image.Resampling.NEAREST if hasattr(Image,"Resampling") else 0)
    left,top=42,325-hh//2
    def pt(x,y):
        return (round(left+(float(x)-origin[0])*scale/grid['resolution']),round(top+hh-(float(y)-origin[1])*scale/grid['resolution']))
    for key,rows,speed,caption in [
        ('map',list(csv.DictReader(open(root/'map.csv'))),MAP_SPEED,'激光 SLAM    /    港区七点巡测与回环'),
        ('nav',[s for s in stages if float(s['sim_s'])<start('visual')],NAV_SPEED,'Nav2    /    货箱间绕障，前往会合点')]:
        times=[float(s['sim_s']) for s in rows]
        coords=[pt(s['x'],s['y']) if key=='map' else pt(s['ax'],s['ay']) for s in rows]
        images=sorted((float(v.stem.split('_')[-1]),v) for v in (root/'frames').glob(key+'_*.jpg'))
        timestamps=[x for x,p in images]
        old=-1
        print(caption,flush=True)
        for t in np.arange(times[0],times[-1],speed/fps):
            i=max(0,bisect.bisect_right(times,t)-1)
            j=max(0,bisect.bisect_right(timestamps,t)-1)
            page=Image.new('RGB',(W,H),'#102334')
            page.paste(bg,(left,top))
            if j!=old:
                picture=Image.open(images[j][1]).resize((448,336))
                old=j
            page.paste(picture,(794,157))
            pen=ImageDraw.Draw(page)
            pen.text((42,47),caption,font=big,anchor='lm',fill='white')
            pen.text((1240,48),f'Gazebo   /   {t:05.1f} s     {speed:g}×',font=small,anchor='rm',fill='#afdedc')
            if key=='nav':
                for k in ('goal1','goal2'):
                    if any(s['stage']==k for s in rows[:i+1]):
                        pen.line([pt(x,y) for x,y in route[k][0]],fill='#674aba',width=6)
                u,v=pt(rows[i]['bx'],rows[i]['by'])
                pen.ellipse((u-10,v-10,u+10,v+10),fill='#06bbd4',outline='#122746',width=2)
            if i>0:pen.line(coords[:i+1],fill='#028d7b',width=4)
            u,v=coords[i]
            pen.ellipse((u-10,v-10,u+10,v+10),fill='#ffa61d',outline='#122746',width=2)
            pen.text((794,526),'A 机   /   前视相机实测画面',font=small,fill='#b9d9e2',anchor='lm')
            pen.text((42,625),'最终保存的激光栅格地图      ·      '+('绿线为 SLAM 估计轨迹' if key=='map' else '紫线为初始规划，绿线为 Gazebo 实测轨迹'),font=small,fill='#b9d9e2',anchor='lm')
            pen.text((42,681),'哈尔滨工程大学    /    未来技术学院    /    康纭瑞',font=small,fill='#f3f7fa',anchor='lm')
            writer.stdin.write(page.tobytes())
if quick:
    frame(start('trot_')+26.4,2,'对角 Trot  /  连续 7 级台阶',6).save(root/'preview.png')
else:
    stages_info=STAGES
    def chunks(i):
        import time
        first=start(stages_info[i][0])
        elapsed=0
        while True:
            if (root/'failure.json').exists():raise RuntimeError('simulation stopped')
            if i==len(stages_info)-1:
                done=(root/'nav.json').exists()
                end=float(stages[-1]['sim_s'])
            else:
                key=stages_info[i+1][0]
                done=any(s['stage'].startswith(key) for s in stages)
                end=start(key) if done else float(stages[-1]['sim_s'])-1
            interval=stages_info[i][1]/fps
            if done or end-first>4:
                while first<end:
                    yield first
                    first+=interval
            if done:break
            if not live or elapsed>900:raise RuntimeError('incomplete recording')
            time.sleep(5)
            elapsed+=5
            refresh()
    encoder=shutil.which('ffmpeg')
    if not encoder:
        import imageio_ffmpeg
        encoder=imageio_ffmpeg.get_ffmpeg_exe()
    with subprocess.Popen([encoder,'-loglevel','error','-y','-f','rawvideo','-pixel_format','rgb24','-s',f'{W}x{H}','-r',str(fps),'-i','-','-vcodec','libx264','-threads','2','-preset','veryfast','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart',str(root/'mission.mp4')],stdin=subprocess.PIPE) as writer:
        navigation(writer)
        for k,(_,speed,title) in enumerate(stages_info):
            print(title,flush=True)
            for t in chunks(k):
                writer.stdin.write(frame(t,k,title,speed).tobytes())
    if writer.returncode:raise RuntimeError('ffmpeg failed')
window.Finalize()

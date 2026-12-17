"""Optional offline VTK cutaway views of the actual Gazebo primitives."""
import sys
import math
import xml.etree.ElementTree as ET
from pathlib import Path
import vtk


def vec(el,key):
    return list(map(float,el.findtext(key,'0 0 0 0 0 0').split()))

def transform_leg(matrix,link,state):
    # Reconstruct link angles from measured FK, using the same assembly branch.
    key=link.get('name')
    if key in ('wheell','wheelr'):
        side=key[-1].upper()
        matrix.Identity()
        matrix.Translate(*(state['w'+a+side] for a in 'xyz'))
        matrix.RotateZ(math.degrees(state['yaw']))
        matrix.RotateX(math.degrees(state['roll']))
    elif key[:2] in ('l_','r_'):
        side=key[0].upper()
        x,h=state['x'+side],state['h'+side]
        d=math.hypot(x,h)
        def bend(d,a,b):return math.acos(min(1,(d*d+a*a-b*b)/(2*a*d)))
        theta=math.atan2(-x,h)+bend(d,.154,.144)
        beta=math.atan2(-x,h)-bend(d,.144,.154)
        a=theta-bend(.19,.154,.144)
        b=beta+bend(.19,.144,.154)
        matrix.Translate(0,.142 if side=='L' else -.142,.255)
        part=key[2:]
        if part=='shank':matrix.Translate(-.154*math.sin(theta),0,-.154*math.cos(theta))
        if part=='tie':matrix.Translate(.086*math.sin(beta+math.pi/9),0,.086*math.cos(beta+math.pi/9))
        matrix.RotateY(math.degrees(a if part in ('upper','tie') else b))
    elif link.find('pose') is not None:matrix.Translate(*vec(link,'pose')[:3])

def render(name,eye,target,scale,objects,states=None):
    renderer=vtk.vtkRenderer()
    win=vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetSize(1600,1050)
    win.SetMultiSamples(0)
    win.AddRenderer(renderer)
    renderer.SetBackground(.83,.88,.90)
    renderer.SetUseFXAA(True)
    renderer.SetUseSSAO(True)
    renderer.SetSSAORadius(scale*.08)
    renderer.SetSSAOBias(scale*.0004)
    renderer.SetSSAOKernelSize(64)
    renderer.SetSSAOBlur(True)
    def draw(v,matrix):
        tr=vtk.vtkTransform()
        tr.DeepCopy(matrix)
        x,y,z,r,p,h=vec(v,'pose')
        tr.Translate(x,y,z)
        tr.RotateZ(math.degrees(h));tr.RotateY(math.degrees(p));tr.RotateX(math.degrees(r))
        if v.find('geometry/box') is not None:
            s=vtk.vtkCubeSource()
            tr.Scale(*vec(v,'geometry/box/size'))
        else:
            s=vtk.vtkCylinderSource()
            s.SetResolution(64)
            s.SetRadius(float(v.findtext('geometry/cylinder/radius')))
            s.SetHeight(float(v.findtext('geometry/cylinder/length')))
            tr.RotateX(90)
        mapper=vtk.vtkPolyDataMapper()
        mapper.SetInputConnection(s.GetOutputPort())
        actor=vtk.vtkActor()
        actor.SetMapper(mapper)
        actor.SetUserTransform(tr)
        prop=actor.GetProperty()
        prop.SetColor(*vec(v,'material/ambient')[:3])
        prop.SetAmbient(.21);prop.SetDiffuse(.76);prop.SetSpecular(.29);prop.SetSpecularPower(25)
        renderer.AddActor(actor)

    for filename,tx,ty,heading in objects:
        for model in ET.parse(root/filename).iter('model'):
            if model.get('name') in ('wall0','wall3','band0','band3','extension-1'):continue
            for link in model.findall('link'):
                matrix=vtk.vtkTransform()
                matrix.Translate(tx,ty,0);matrix.RotateZ(heading)
                matrix.Translate(*vec(model,'pose')[:3])
                if states and filename in states:
                    row=states[filename]
                    matrix.Translate(row['bx'],row['by'],row['z'])
                    for k,fn in [('yaw',matrix.RotateZ),('true_pitch',matrix.RotateY),('roll',matrix.RotateX)]:
                        fn(math.degrees(row[k]))
                    transform_leg(matrix,link,row)
                elif link.get('name') in ('wheell','wheelr'):
                    matrix.Translate(0,.1745 if link.get('name')=='wheell' else -.1745,.065)
                elif link.find('pose') is not None:
                    matrix.Translate(*vec(link,'pose')[:3])
                for v in link.findall('visual'):
                    x,y,z,*_=vec(v,'pose')
                    if not rough and filename=='deck.world' and (z>2.2 or y< -2.8 or x< -1.24):
                        continue
                    # Legacy jaw spring trim omitted the socket height in its local visual pose.
                    if filename=="peer.sdf" and x==-.277 and abs(z)<.07:
                        z+=vec(model.find("link[@name='claw0']"),"pose")[2]
                        v.find("pose").text=" ".join(map(str,[x,y,z,*vec(v,"pose")[3:]]))
                    if rough and filename=='deck.world':
                        if model.get('name')=='harbour' and (abs(x)>16 or y>16):continue
                        if states and (y<-.95 and z>.035 or x<3 and z>.03 or z>2.2):continue
                    if not rough and states and filename=='deck.world':
                        if model.get('name')=='shipyard' and z>.01:continue
                        if model.get('name') not in ('deck','lower_deck','gangway','landing','shipyard') and not model.get('name').startswith(('step_','ridge_','stanchion1','curb1','compressor1','extension1','bulkhead')):continue
                        if y<-.73 and z>.04 or z>1.65 or x<3 and z>.05:continue
                    draw(v,matrix)
    lighting=vtk.vtkLightKit()
    lighting.SetKeyLightIntensity(.92)
    lighting.SetKeyToFillRatio(2.2)
    lighting.AddLightsToRenderer(renderer)
    camera=renderer.GetActiveCamera()
    camera.SetPosition(*eye);camera.SetFocalPoint(*target);camera.SetViewUp(0,0,1)
    camera.ParallelProjectionOn();camera.SetParallelScale(scale)
    renderer.ResetCameraClippingRange()
    win.Render()
    shot=vtk.vtkWindowToImageFilter();shot.SetInput(win);shot.Update()
    writer=vtk.vtkPNGWriter();writer.SetInputConnection(shot.GetOutputPort())
    writer.SetFileName(str(root/name));writer.Write()
    win.Finalize()

if __name__=='__main__':
    root=Path(sys.argv[1])
    rough='step_07' in (root/'deck.world').read_text()
    if len(sys.argv)==2:
        render('assembly.png',(1.7,-2.25,1.29),(.065,0,.29),.37,[('survey.sdf',0,0,0)])
        render('room.png',((-1,-15,13) if rough else (-2,-11,11)),(4.85 if rough else 2.5,1 if rough else 0,.62),6.65 if rough else 4.25,[('deck.world',0,0,0),('survey.sdf',0,0,0),('peer.sdf',5.5,0,0)])
        render('receiver.png',(-1.8,-1.35,.94),(-.1,0,.30),.346,[('peer.sdf',0,0,0)])
    if rough and len(sys.argv)==2:
        render('stairs.png',(4.4,-3.15,2.67),(7.32,0,.47),1.68,[('deck.world',0,0,0)],{'cutaway':True})
    if (root/'gait.csv').exists():
        import numpy as np
        track=np.genfromtxt(root/'gait.csv',delimiter=',',names=True,encoding='utf8',dtype=None)
        states={}
        for file in ('survey','peer'):
            states[file+'.sdf']=np.genfromtxt(root/'nav'/(file+'_lqr.csv'),delimiter=',',names=True)
        def shot(name,t):
            pair={k:a[np.argmin(abs(a['sim_s']-t))] for k,a in states.items()}
            x=sum(row['bx'] for row in pair.values())/2
            z=sum(row['z'] for row in pair.values())/2
            render(name,(x+1.34,-3.5,z+1.29),(x,0,z+.277),.53,
                   [('deck.world',0,0,0),('survey.sdf',0,0,0),('peer.sdf',0,0,0)],pair)
        cycle=min(11,int(max(track['cycle'])))
        rows=track[track['cycle']==cycle]
        shot('stride.png',rows['sim_s'][np.argmin(abs(rows['phase']-1.15))])
        if rough:
            shot('landing.png',track[-1]['sim_s'])
            if (root/'descent.csv').exists():
                down=np.genfromtxt(root/'descent.csv',delimiter=',',names=True,encoding='utf8',dtype=None)
                rows=down[down['cycle']==11]
                shot('descending.png',rows['sim_s'][np.argmin(abs(rows['phase']-6.31))])

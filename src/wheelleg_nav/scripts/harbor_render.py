"""Optional offline path tracing of the generated SDF. No poses used by the controllers."""
import sys, os, math
from collections import defaultdict
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import cv2
import vtk
from showcase import vec,transform_leg
import mitsuba as mi
mi.set_variant('scalar_rgb')
import drjit as dr
dr.set_thread_count(int(os.getenv('CPUS','3')))
cv2.setNumThreads(1)
root=Path(sys.argv[1])
def mat(shift):
    tr=vtk.vtkTransform()
    tr.Translate(*shift)
    return tr
def unit(n):
    if n==4:
        v=[[i,j,k] for i in [-.5,.5] for j in [-.5,.5] for k in [-.5,.5]]
        quads=[[0,1,3,2],[4,6,7,5],[0,4,5,1],[2,3,7,6],[0,2,6,4],[1,5,7,3]]
        f=[(a,b,c) for a,b,c,d in quads]+[(a,c,d) for a,b,c,d in quads]
    else:
        v=[(math.cos(2*math.pi*i/n),math.sin(2*math.pi*i/n),z) for z in [-.5,.5] for i in range(n)]
        f=[]
        for i in range(n):
            j=(i+1)%n
            f.extend([(i,j,j+n),(i,j+n,i+n)])
        for i in range(1,n-1):f.extend([(0,i+1,i),(n,n+i,n+i+1)])
    return np.array(v),np.array(f)
cube=unit(4)
cylinder=unit(36)
def geometry(states):
    batches=defaultdict(list)
    rng=np.random.default_rng(17)
    for filename in ('deck.world','survey.sdf','peer.sdf'):
        for model in ET.parse(root/filename).iter('model'):
            for link in model.findall('link'):
                if filename=='deck.world':
                    base=mat(vec(model,'pose')[:3])
                elif states:
                    s=states[filename]
                    base=mat((s['bx'],s['by'],s['z']))
                    base.RotateZ(math.degrees(s['yaw']))
                    base.RotateY(math.degrees(s['true_pitch']))
                    base.RotateX(math.degrees(s['roll']))
                    transform_leg(base,link,s)
                else:
                    base=mat([0 if filename=='survey.sdf' else 5.5,0,0])
                    if link.get('name') in ('wheell','wheelr'):
                        base.Translate(0,.1745 if link.get('name')=='wheell' else -.1745,.065)
                    else:base.Translate(*vec(link,'pose')[:3])
                for vis in link.findall('visual'):
                    x,y,z,r,p,h=vec(vis,'pose')
                    tr=vtk.vtkTransform()
                    tr.DeepCopy(base)
                    tr.Translate(x,y,z)
                    tr.RotateZ(math.degrees(h));tr.RotateY(math.degrees(p));tr.RotateX(math.degrees(r))
                    col=np.clip(vec(vis,'material/ambient')[:3],.03,.985)**2.05
                    if vis.find('geometry/box') is not None:
                        V,F=cube
                        w,d,t=vec(vis,'geometry/box/size')
                        tr.Scale(w,d,t)
                    else:
                        V,F=cylinder
                        rad=float(vis.findtext('geometry/cylinder/radius'))
                        tr.Scale(rad,rad,float(vis.findtext('geometry/cylinder/length')))
                    key='metal'+''.join('%02x'%int(i*255) for i in col) if filename!='deck.world' else 'paint'
                    if model.get('name')=='quay' and z<0:key='slab'
                    if model.get('name')=='harbour' and z<-.52:key='sea'
                    M=tr.GetMatrix()
                    m=np.array([[M.GetElement(i,j) for j in range(4)] for i in range(3)])
                    pts=V@m[:,:3].T+m[:,3]
                    batches[key].append((pts,F,col))
    return batches

def texture(key):
    rng=np.random.default_rng(141)
    h,w=1024,1536
    a=np.ones((h,w),np.float32)
    for size,strength in [(5,.053),(23,.05),(73,.037),(200,.042),(450,.05),(1500,.087)]:
        noise=rng.standard_normal((size if key=='slab' else size*3,max(1,size//3) if key=='sea' else size)).astype('f')
        a+=strength*cv2.resize(noise,(w,h),interpolation=cv2.INTER_CUBIC)
    return mi.Bitmap(np.maximum(.09,a).astype('f'))
def objects(states):
    for key,parts in geometry(states).items():
        points=np.concatenate([p for p,f,c in parts])
        faces=[]
        colors=[]
        offset=0
        for p,f,c in parts:
            faces.append(f+offset)
            colors.append(np.tile(c,(len(p),1)))
            offset+=len(p)
        F=np.concatenate(faces)
        uv=key in ['slab','sea']
        props=mi.Properties()
        color={'type':'mesh_attribute','name':'vertex_color'}
        if uv:
            tex=np.asarray(texture(key)).squeeze()
            tex=tex[:,:,None]*np.array(parts[0][2],'f')
            color={'type':'bitmap','bitmap':mi.Bitmap(np.ascontiguousarray(tex)),'raw':True}
        if key.startswith('metal'):
            color={'type':'rgb','value':parts[0][2].tolist()}
            bsdf={'type':'roughplastic','diffuse_reflectance':color,'alpha':.24,'distribution':'ggx'}
        else:bsdf={'type':'diffuse','reflectance':color}
        props['bsdf']=mi.load_dict(bsdf)
        mesh=mi.Mesh(key,len(points),len(F),props,has_vertex_texcoords=uv)
        mesh.add_attribute('vertex_color',3,np.concatenate(colors).astype('f').ravel())
        prm=mi.traverse(mesh)
        prm['vertex_positions']=points.astype('f').ravel()
        prm['faces']=F.astype('uint32').ravel()
        if uv:prm['vertex_texcoords']=((points[:,:2]-[4.8,0])/[13.8,8.4]+.5).astype('f').ravel()
        prm.update()
        yield key,mesh
def render(name,eye,target,fov,states=None):
    w=int(os.getenv('WIDTH','1440'))
    scene={'type':'scene','integrator':{'type':'path','max_depth':4},
        'sensor':{'type':'perspective','fov':fov,'to_world':mi.ScalarTransform4f.look_at(origin=eye,target=target,up=[0,0,1]),
                  'film':{'type':'hdrfilm','width':w,'height':round(w*.625),'rfilter':{'type':'gaussian'}}},
        'sky':{'type':'constant','radiance':{'type':'rgb','value':[.47,.62,.81]}},
        'sun':{'type':'directional','direction':[-.54,.81,-1.32],'irradiance':{'type':'rgb','value':[3.52,3.13,2.61]}}}
    scene.update(objects(states))
    sc=mi.load_dict(scene)
    print('render',name,flush=True)
    frame=mi.render(sc,spp=int(os.getenv('SPP','16')))
    mi.util.write_bitmap(str(root/name),frame,write_async=False)
if __name__=='__main__':
    if 'port' in sys.argv:
        render('harbor.png',[-3.7,-14.5,10.5],[4.88,2.15,2.05],59)
    for stage in ('stride','descending','turn','redock'):
        if stage not in sys.argv:continue
        if stage in ('turn','redock'):
            import csv
            table=[r for r in csv.DictReader(open(root/'ground_truth.csv')) if r['stage']==('turn' if stage=='turn' else 'return_lock')]
            middle=min(table,key=lambda r:abs(math.cos(float(r['ah'])))) if stage=='turn' else table[len(table)//2]
            t=float(middle['sim_s'])
        else:
            g=np.genfromtxt(root/('gait.csv' if stage=='stride' else 'descent.csv'),names=True,delimiter=',')
            rows=g[g['cycle']==11]
            t=rows['sim_s'][np.argmin(abs(rows['phase']-(1.15 if stage=='stride' else 6.31)))]
        states={}
        for file in ['survey','peer']:
            a=np.genfromtxt(root/'nav'/(file+'_lqr.csv'),delimiter=',',names=True)
            states[file+'.sdf']=a[np.argmin(abs(a['sim_s']-t))]
        x,y,z=np.mean([[s[k] for k in ('bx','by','z')] for s in states.values()],axis=0)
        sign=-1 if stage in ('descending','redock') else 1
        eye=[x+.61*sign,y-1.21,z+.724] if stage!='turn' else [x+.72,y-1.83,z+1.59]
        # The leading wheel is three risers below the follower on descent.
        descent=stage=='descending'
        render(stage+'_ray.png',eye,[x,y,z+(.222 if descent else .27)],69 if descent else 62,states)

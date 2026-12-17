"""Side elevations of the two inspection models and the original wheelleg_1 CAD."""
from pathlib import Path
import sys, subprocess
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch
from matplotlib.collections import PolyCollection
from ament_index_python.packages import get_package_share_directory

plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,'text.color':'#142e41'})
root=Path(sys.argv[1])
fig,axes=plt.subplots(1,3,figsize=(12.4,5.8),facecolor='#f2f6f6')
fig.subplots_adjust(left=.025,right=.975,top=.75,bottom=.18,wspace=.05)
fig.text(.048,.914,'从侧面看，腿为什么变了？',size=21,weight='bold')
fig.text(.05,.861,'三幅图使用相同比例，均以轮轴为水平基准。支点位置取自对应模型。',size=11,color='#476475')
ink='#293d50'
teal='#00847e'
orange='#d1782f'
for ax,title in zip(axes,['01   旧版 Gazebo 外形','02   ICMA 折角四连杆','03   学长的原始 CAD']):
    ax.set_aspect('equal')
    ax.set(xlim=(-.24,.19),ylim=(-.025,.401))
    ax.set_title(title,loc='left',pad=9,weight='bold',fontsize=13)
    ax.axis('off')
    ax.axhline(.065,ls=':',color='#9db2bc',lw=1)
    ax.axhline(0,color='#8ca5b3',lw=1)
def rod(ax,p,q,c):
    ax.plot(*zip(p,q),lw=12,color=c,solid_capstyle='round')
    ax.plot(*zip(p,q),lw=3,color='white',alpha=.15)
def dot(ax,p):
    ax.add_patch(Circle(p,.013,fc='#c7d6da',ec=ink,lw=1.5,zorder=4))
    ax.add_patch(Circle(p,.005,fc=ink,zorder=5))
for ax in axes[:2]:
    ax.add_patch(FancyBboxPatch((-.146,.249),.292,.127,'round,pad=0.002,rounding_size=.009',fc='#ccdade',ec='none'))
    for r,c in [(.065,ink),(.049,'#d4e0e1'),(.042,ink),(.019,orange)]:ax.add_patch(Circle((0,.065),r,fc=c,zorder=3))
a,b,c,d,w=(.071,.302),(-.061,.302),(-.137,.19),(-.015,.19),(0,.065)
for u,v in [(a,b),(b,c),(a,d),(c,d),(b,d),(d,w),(c,w)]:rod(axes[0],u,v,ink)
for p in [a,b,c,d]:dot(axes[0],p)
xml=ET.parse(root/'survey.sdf')
def xy(name):
    q=xml.find(f"model/link[@name='r_{name}']/pose").text
    return np.fromstring(q,sep=' ')[[0,2]]
o,e,f=map(xy,['upper','shank','tie'])
p=e+f-o
for u,v,col in [(o,e,ink),(o,f,ink),(f,p,ink),(p,e,teal),(e,w,teal)]:rod(axes[1],u,v,col)
for u in (o,e,f,p):dot(axes[1],u)
path=Path(get_package_share_directory('wheelleg_1'))/'description/robot.urdf.xacro'
urdf=ET.fromstring(subprocess.check_output(['xacro',str(path)]))
def pose(key):
    j=next((j for j in urdf.findall('joint') if j.find('child').get('link')==key),None)
    if j is None:return np.eye(4)
    o=j.find('origin')
    m=np.eye(4)
    if o is not None:
        m[:3,:3]=Rotation.from_euler('xyz',np.fromstring(o.get('rpy','0 0 0'),sep=' ')).as_matrix()
        m[:3,3]=np.fromstring(o.get('xyz','0 0 0'),sep=' ')
    return pose(j.find('parent').get('link'))@m
for name,color in zip(['legl2_','legl3_','legl4_','legl1_','wheell_'],[orange,ink,teal,ink,ink]):
    mesh=urdf.find(f"link[@name='{name}']/visual/geometry/mesh").get('filename').replace('file://','')
    faces=np.fromfile(mesh,offset=84,dtype=[('normal','3f4'),('pts','(3,3)f4'),('attr','u2')])['pts']
    m=pose(name)
    pts=faces@m[:3,:3].T+m[:3,3]-pose('wheell_')[:3,3]+[0,0,.065]
    axes[2].add_collection(PolyCollection(pts[:,:,[0,2]],color=color,linewidths=.25))
for x,s in zip([.043,.364,.686],['两个上支点是固定造型。','同轴驱动，绿色下杆折角 20°。','原始 STL 投影，保留摇臂折角。']):
    fig.text(x,.132,s,fontsize=11)
fig.text(.043,.049,'右图来自 wheelleg_1 的零位模型，与国创最终版装配及实物照片存在区别。',fontsize=10,color='#486171')
fig.savefig(root/'legs.png',dpi=117)

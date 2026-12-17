"""Static figures for checking the experiment without a browser."""
import csv
import json
import sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml

root=Path(sys.argv[1])
def records(name):
    with (root/name).open() as f:
        return list(csv.DictReader(f))

def coords(rows,x,y):
    return np.array([(float(r[x]),float(r[y])) for r in rows]).T

def data(name):
    return json.loads((root/name).read_text())

s=data('metrics.json')
rough=s['terrain']=='stairs'
plans=data('plans.json')
g=yaml.safe_load((root/'deck.yaml').read_text())
img=plt.imread(root/'map.png')
ox,oy,_=g['origin']
h,w=img.shape[:2]
res=g['resolution']
a=records('map.csv')
b=records('ground_truth.csv')
nav=[r for r in b if r['stage'].startswith('goal')]
dock=[r for r in b if r['stage'] in ['visual','capture']]
plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,'text.color':'#17364a',
                     'axes.titlesize':15,'axes.titleweight':'bold','axes.titlecolor':'#17364a',
                     'xtick.color':'#536c7b','ytick.color':'#536c7b','axes.edgecolor':'#aab8be'})
fig,axes=plt.subplots(1,2,figsize=(13.2,6.3),facecolor='#f4f7f8')
fig.subplots_adjust(left=.055,right=.98,top=.81,bottom=.17,wspace=.13)
fig.text(.052,.90,('港区巡检' if rough else '海洋装备舱巡检')+'   /   双机自主会合',fontsize=20,weight='bold')
fig.text(.98,.90,'ROS 2 Humble   ·   Gazebo Classic   /   '+root.name,ha='right')
for ax in axes:
    ax.imshow(img,extent=(ox,ox+w*res,oy,oy+h*res),interpolation='nearest')
    ax.set_xticks(range(-1,7))
    ax.set_yticks(range(-2,3))
    ax.grid(alpha=.17)
    if rough:
        ax.set(xlim=(-2.15,7),ylim=(-4.2,4.2))
        ax.text(1.05,.88,'货箱',ha='center',fontsize=8)
        continue
    ax.text(2.35,0,'泵组',ha='center',va='center',weight='bold')
l,r=axes
l.set_title('01     激光建图与回环',loc='left',pad=10)
r.set_title('02     Nav2 绕障与近距对接',loc='left',pad=10)
l.plot(*coords(a,'x','y'),color='#00817d',lw=2.8,label='SLAM 位姿估计')
for i in range(7):
    rec=[v for v in a if v['stage']=='survey'+str(i)][-1]
    x,y=float(rec['x']),float(rec['y'])
    l.scatter(x,y,s=210,c='#006462',zorder=3)
    l.text(x,y,str(i+1),color='white',fontsize=9,ha='center',va='center',weight='bold')
r.plot(*coords(nav,'ax','ay'),lw=4.5,color='#048b7f',label='A 机实测')
for i,key in enumerate(['goal1','goal2']):
    r.plot(*np.array(plans[key][0]).T,ls='--',lw=2.1,color='#4a4fc4',label=None if i else '初始规划')
    x,y=s[key]['target'][:2]
    r.scatter(x,y,marker='o',s=60,c='#122f44',zorder=4)
    r.text(x-.47 if i==0 else x,y+.21,['巡检','会合'][i],ha='center')
r.plot(*coords(dock,'ax','ay'),color='#b12e72',lw=4,label='视觉接近')
peer=[v for v in b if v['stage']=='rendezvous']
r.plot(*coords(peer,'bx','by'),lw=4,color='#ce570c',label='B 机就位')
r.text(-.20,.24,'A 机出发',ha='center')
r.text(5.65,.22,'B 机',ha='center')
for ax in axes:
    ax.legend(loc='upper center',bbox_to_anchor=(.5,-.09),frameon=False,ncol=4,fontsize=10,handlelength=1.7,columnspacing=1.1)
fig.text(.055,.036,'坐标单位为米，地图每格 2.5 厘米。左图为预设巡测点的闭环巡测，右图为两次导航首条规划与 Gazebo 采样轨迹。',fontsize=10)
fig.savefig(root/'routes.png',dpi=125)

fig,axs=plt.subplots(3,1,figsize=(11,7),sharex=True,facecolor='#f4f7f8')
for robot,label,color in [('survey','A','#007c80'),('peer','B','#c85619')]:
    t=np.genfromtxt(root/f'nav/{robot}_lqr.csv',delimiter=',',names=True)
    linked=t['sim_s'][t['linked']==1][0]
    axs[0].plot(t['sim_s'],np.rad2deg(t['true_pitch']),color=color,label=label+' 机')
    axs[1].plot(t['sim_s'],t['v'],color=color,label=label+' 机实测')
    axs[2].plot(t['sim_s'],t['tl'],color=color,label=label+' 机左轮')
    if label=='A':
        axs[1].plot(t['sim_s'],t['cmd_v'],color='#494684',alpha=.8,ls='--',label='A 机指令')
for ax,y in zip(axs,['俯仰角 (°)','轮速折算 (m/s)','力矩 (N·m)']):
    ax.set_ylabel(y)
    ax.grid(alpha=.16)
    ax.fill_between(t['sim_s'],0,1,where=t['linked']>0,color='#b0dada',alpha=.4,transform=ax.get_xaxis_transform())
    ax.legend(loc='upper right',ncol=3,fontsize=9)
axs[0].set_title('双机动态平衡与联合运动    /    阴影为连接阶段',loc='left')
axs[-1].set_xlabel('Gazebo 仿真时间 (s)')
fig.tight_layout()
fig.savefig(root/'balance.png',dpi=135)

from evidence import load
m=load(root/'mechanism.csv')
t=m['time']
lock=t[m['linked']==1][0]
release=t[m['released']==1][0]
fig,axes=plt.subplots(2,2,figsize=(12,6.4),facecolor='#f4f7f8')
a,b,c,d=axes.ravel()
for i,color in enumerate(['#00817d','#ca530f','#4a4fc4'],1):
    a.plot(t-lock,np.degrees(m['q'+str(i)]),color=color,label=f'驱动 {i}')
    b.plot(t-lock,m['j'+str(i)]*1e3,color=color,label=f'卡扣 {i}')
c.plot(t-lock,m['depth']*1000,color='#b12e72',label='插入深度')
c.plot(t-lock,1000*np.hypot(m['ey'],m['ez']),color='#00817d',label='径向误差')
d.plot(t-lock,m['force'],color='#ca530f',label='三处接触力模长之和')
for ax,title in zip([a,b,c,d],['驱动关节角（°）','卡扣行程（mm）','尖端相对卡扣面（mm）','接触模型负载（N）']):
    ax.set_title(title,loc='left',fontsize=13)
    if ax==a:
        ax.set_xlim(-5,t[-1]-lock)
        ax.axvspan(0,release-lock,color='#b0dada',alpha=.45)
        ax.text(release-lock,.8,'释放',transform=ax.get_xaxis_transform())
    else:
        ax.set_xlim(-2.4,.55)
        ids=(t-lock>-2.4)&(t-lock<.55)
        for line in ax.lines:
            line.set_data(t[ids]-lock,line.get_ydata()[ids])
        ax.relim();ax.autoscale_view(scalex=False)
    ax.axvline(0,ls='--',lw=1,color='#526479')
    ax.legend(fontsize=9,loc='upper left',ncol=3)
    ax.set_xlabel('相对锁止时刻（s）')
    ax.grid(alpha=.16)
fig.tight_layout(pad=1.7)
fig.savefig(root/'contact.png',dpi=130)

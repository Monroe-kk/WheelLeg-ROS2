"""Compare actual wheel centres against the 50 mm risers. No odometry proxy."""
import json,sys
from pathlib import Path
import numpy as np
from terrain import EDGE,N,RISE,PITCH
from compare_gait import probe
def measure(path,robot):
    a=np.genfromtxt(path/'nav'/(robot+'_lqr.csv'),delimiter=',',names=True)
    x=np.stack([a['wxL'],a['wxR']])
    z=np.stack([a['wzL'],a['wzR']])-.065
    return dict(folder=path.name,robot=robot,max_wheel_x_m=float(x.max()),
        max_tyre_height_mm=float(1000*z.max()),peak_pitch_deg=float(np.degrees(np.max(abs(a['true_pitch'])))),
        both_wheels_cross=bool(np.any((x.min(0)>EDGE)&(z.min(0)>=RISE-.002))))
if __name__=='__main__':
    target,solo,wheel,*extra=map(Path,sys.argv[1:])
    for directory in (target,solo,wheel,*extra):
        import xml.etree.ElementTree as ET
        steps=ET.parse(directory/'deck.world').findall(".//model[@name='quay']//collision")
        profile=[(float(e.findtext('pose').split()[0]),float(e.findtext('geometry/box/size').split()[2])) for e in steps if e.get('name').startswith('step_')]
        np.testing.assert_allclose(profile,[(EDGE+(n+.5)*PITCH,RISE*(n+1)) for n in range(N)])
    data={'single':measure(solo,'survey'),'coupled_wheels':{**measure(wheel,'peer'),**probe(wheel)}}
    record=json.loads((wheel/'trial.json').read_text())
    data['coupled_wheels'].update(stop=record.get('stop'),command_mps=record.get('wheel_command',.18))
    data['prior_trials']=[{**measure(d,'peer'),**probe(d)} for d in extra]
    data['coupled_gait']=json.loads((target/'gait.json').read_text())
    (target/'stair_controls.json').write_text(json.dumps(data,indent=2))
    print(data)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle
    plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,'text.color':'#163749',
        'axes.titleweight':'bold','axes.titlecolor':'#17384b','axes.edgecolor':'#cedadd',
        'xtick.color':'#536c7b','ytick.color':'#536c7b'})
    fig,axes=plt.subplots(1,3,figsize=(13.5,5.5),facecolor='#f1f6f6')
    fig.subplots_adjust(left=.062,right=.974,top=.77,bottom=.22,wspace=.27)
    fig.text(.055,.88,'轮式与四足对照    /    同一组 50 mm 台阶',weight='bold',size=18)
    fig.text(.97,.889,'GAZEBO    /    轮心实测',ha='right')
    for i,(folder,name,color,label) in enumerate([(solo,'survey','#b65027','01   单体双轮'),(wheel,'peer','#9a691a','02   合体轮式'),(target,'peer','#087973','03   合体 Trot')]):
        a=np.genfromtxt(folder/'nav'/(name+'_lqr.csv'),delimiter=',',names=True)
        ax=axes[i]
        if i==1:
            start=float(next(r['sim_s'] for r in __import__('csv').DictReader(open(folder/'ground_truth.csv')) if r['stage']=='wheel_test'))
            a=a[a['sim_s']>=start]
        if i==2:
            control=np.loadtxt(target/'gait.csv',delimiter=',',skiprows=1,usecols=(0,1))
            a=a[(a['sim_s']>=control[0,0])&(a['sim_s']<=control[control[:,1]==3,0][-1])]
        x=(a['wxL']-EDGE)*1e3
        z=a['wzL']*1e3
        for j in range(2):
            ax.fill_between([j*200,(j+1)*200],0,(j+1)*50,color='#9badb6')
            ax.plot([j*200,(j+1)*200],[(j+1)*50]*2,color='#46637a',lw=2)
        ax.plot(x,z,color=color,lw=2.4)
        ax.scatter([x[-1]],[z[-1]],s=38,color=color)
        ax.add_patch(Circle((x[-1],z[-1]),65,fc=color,ec='none',alpha=.18))
        ax.add_patch(Circle((x[-1],z[-1]),65,fill=False,ec=color,lw=2))
        ax.set_title(label,loc='left',pad=12)
        ax.set(xlim=(-166,310),ylim=(-8,239),xticks=[-100,0,100,200,300],yticks=[0,50,100,150,200])
        ax.set_aspect('equal')
        ax.grid(alpha=.19)
        if not i:ax.set_ylabel('轮心离地高度 (mm)')
        ax.set_xlabel('距第一级边缘 (mm)')
    fig.text(.055,.093,'曲线为各组最前方左轮轮心，圆为该段末帧的轮胎。第三幅截取上楼前 3 轮。',color='#395864')
    fig.text(.055,.042,'不同模式的起步距离、速度及停止条件有别，每种设置各试一次。',color='#395864')
    fig.savefig(target/'controls.png',dpi=126)
    plt.close(fig)

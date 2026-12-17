"""Render independent audit data and embed a local browser player."""
import json
import numpy as np
from pathlib import Path
from terrain import EDGE,N,RISE,PITCH,START
from gait import NAMES
from footprint import samples

def export(root,replay,stats,down=False):
    plan,xyz,com,tm,margins=replay
    t=plan['sim_s']
    rough=stats['terrain']=='stairs'
    env=[]
    trot=rough and not down
    env+=[[EDGE+i*PITCH,PITCH if i<N-1 else 1.84,RISE*(i+1)] for i in range(N)]
    rows=[]
    q=slice(None,None,5)
    for name in (('peer','survey') if down else ('survey','peer')):
        a=samples(root/'nav'/(name+'_lqr.csv'))
        rows.extend([np.interp(t[q],a['sim_s'],a[k]) for k in ('bx','z','true_pitch')])
    dat=np.column_stack([t[q]-t[0],plan['cycle'][q],plan['phase'][q],xyz[q].reshape(-1,12),com[q],*rows])
    data=dict(down=down,env=env if rough else [],raw=dat.round(5).tolist(),rough=rough)
    html=Path(__file__).with_name('walk.html').read_text()
    if down:
        html=html.replace('stride.png','descending.png').replace('footsteps.csv','return_steps.csv').replace('gait.png','descent.png').replace('gait.json','descent.json')
    (root/('return_walk.html' if down else 'walk.html')).write_text(html.replace('/*TELEMETRY*/',json.dumps(data,separators=(',',':'))))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,'text.color':'#193448',
        'axes.titleweight':'bold','axes.titlecolor':'#17384b','axes.edgecolor':'#cedadd',
        'xtick.color':'#536c7b','ytick.color':'#536c7b'})
    fig,ax=plt.subplots(3,1,figsize=(12,8.2),facecolor='#f3f7f7',gridspec_kw=dict(height_ratios=[1,1.1,.8]))
    fig.subplots_adjust(top=.88,left=.09,right=.97,bottom=.08,hspace=.62)
    fig.text(.063,.94,('室外港区   /   '+('单足轮换下楼' if down else '对角 Trot 上楼') if rough else '装备舱   /   平地四足验收'),fontsize=20,weight='bold')
    fig.text(.969,.945,'GAZEBO   /   '+root.name,ha='right')
    times=t-t[0]
    palette=['#be4a2c','#d18c07','#067b76','#3353a5']
    ix=plan["cycle"]==1
    for i,label in enumerate(['左后 RL','右后 RR','左前 FL','右前 FR']):
        ax[0].plot(times[ix],(xyz[ix,i,2]-.065)*1000,color=palette[i],lw=2.2,label=label)
        ax[1].plot(xyz[:,i,0],(xyz[:,i,2]-.065)*1000,color=palette[i],lw=1.3)

    ax[0].legend(ncol=4,loc='lower right',bbox_to_anchor=(1,1.03),borderaxespad=0,frameon=False,fontsize=10)
    ax[0].set_title('01   首轮抬腿顺序    /    时间 (s)',loc='left',pad=11)
    ax[0].set_ylabel('轮底高度 (mm)')
    if rough:
        for x,w,h in env:ax[1].fill_between([x,min(x+w,xyz[:,:,0].max()+.05)],0,h*1000,color='#b5c8ce')
    ax[1].set_title('02   四个轮足的实测轨迹    /    前进位置 (m)',loc='left',pad=11)
    ax[1].set_ylabel('轮底高度 (mm)')
    ax[2].scatter(tm-t[0],1000*margins,s=2,color='#067774')
    ax[2].axhline(0,color='#ba502d',ls='--',lw=1.2)
    ax[2].set_title('03   对角两足中较低者的净空    /    时间 (s)' if trot else '03   单足抬高超过 5 mm 时的支撑三角形余量    /    时间 (s)',loc='left',pad=11)
    ax[2].set_ylabel('有符号距离 (mm)')
    for a in ax:a.grid(alpha=.16)
    fig.savefig(root/('descent.png' if down else 'gait.png'),dpi=132)
    plt.close(fig)

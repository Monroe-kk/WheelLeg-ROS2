"""Compare paired conditions and publish all attempts including non-retentions."""
from pathlib import Path
import sys, json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

root=Path(sys.argv[1])
rows=json.loads((root/'results.json').read_text())
names={'fixed':'固定头','visual':'视觉伺服','fusion':'融合伺服'}
colors=['#6e7898','#bd6227','#007971']
cases=sorted(set(r['case'] for r in rows))
def find(i,g):
    return next(r for r in rows if r['case']==i and r['group']==g)
def fmt(row,key):
    return '—' if row.get(key) is None else f'{row[key]:.2f}'
info={}
for group in names:
    runs=[find(i,group) for i in cases]
    ok=[r for r in runs if r['success']]
    info[group]={'success':len(ok),'attempts':len(runs)}
    for k in ['lock_s','lateral_mm','axis_deg','max_force_N','pitch_deg']:
        info[group][k]=float(np.mean([r[k] for r in ok])) if ok else None
common=[i for i in cases if all(find(i,g)['success'] for g in names)]
summary=dict(by_group=info,shared_success_cases=common,
             shared_mean_radial_mm={g:float(np.mean([find(i,g)['lateral_mm'] for i in common])) if common else None for g in names})
(root/'summary.json').write_text(json.dumps(summary,indent=2))
print(summary)
plt.rcParams.update({'font.family':'Noto Sans CJK JP','font.size':11,'text.color':'#16384b',
    'axes.titleweight':'bold','axes.titlecolor':'#16384b','axes.edgecolor':'#cbd5dd','axes.spines.right':False,'axes.spines.top':False})
fig,axes=plt.subplots(2,2,figsize=(12,8),facecolor='#f4f7f8')
fig.subplots_adjust(left=.065,right=.98,top=.795,bottom=.11,hspace=.48,wspace=.16)
fig.text(.06,.92,'首尾对接   /   三组控制策略对比',fontsize=21,weight='bold')
fig.text(.06,.875,'　　'.join(f"{name}    {info[g]['success']} / {len(cases)}" for g,name in names.items()),fontsize=13)
x=np.arange(len(cases))
for ax,k,title in zip(axes.ravel(),['lateral_mm','axis_deg','lock_s','max_force_N'],
                     ['锁止径向误差（mm）','锁止轴线夹角（°）','首次识别至锁止（s）','模型接触力峰值（N）']):
    ax.set_title(title,loc='left',pad=10,fontsize=13)
    for j,g in enumerate(names):
        for pos,i in enumerate(cases):
            r=find(i,g)
            u=pos+(j-1)*.26
            if r['success']:
                ax.bar(u,r[k],width=.235,color=colors[j],label=names[g] if pos==0 else None)
                ax.annotate(fmt(r,k),(u,r[k]),xytext=(0,4),textcoords='offset points',ha='center',fontsize=8)
            else:
                ax.text(u,.06,'×',transform=ax.get_xaxis_transform(),ha='center',color=colors[j],weight='bold',fontsize=15)
    ax.set_xticks(x,['工况 '+str(i) for i in cases])
    ax.set_xlim(-.55,len(x)-.45)
    ax.set_ylim(0,max(1e-3,ax.get_ylim()[1])*1.2)
    ax.grid(axis='y',alpha=.15); ax.set_axisbelow(True)
from matplotlib.patches import Patch
fig.legend(handles=[Patch(color=c,label=name) for c,name in zip(colors,names.values())],frameon=False,ncol=3,loc='upper right',bbox_to_anchor=(.98,.95))
fig.text(.06,.028,'× 表示未通过锁止验收，不计入成功试次均值。每种组合独立启动一次。三组均使用相同的底层平衡控制。',fontsize=10)
fig.savefig(root/'comparison.png',dpi=135)
parts=['''<!DOCTYPE html><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>首尾对接对比</title>
<style>body{font:16px/1.7 system-ui,sans-serif;margin:4% auto;max-width:1120px;padding:0 18px;color:#183548}img{width:100%}table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}th,td{padding:9px;border-bottom:1px solid #ddd;text-align:right;white-space:nowrap}th{background:#e7eff3}a{color:#075c61}small{color:#486477}.bad{background:#fff0e7}div{overflow:auto}</style>
<h1>近距首尾对接 · 配对试验</h1>
<p>固定头只控制底盘。视觉伺服直接用单帧 PnP 控制底盘和机构。融合组加入两车惯性及轮速预测、视觉更新与关节反馈。所有试次使用同一近场场景、底层滤波和 LQR。每格一次，结果仅适用于本轮工况。</p>
<img src="comparison.png" alt="三组对比"><p><a href="results.csv">下载逐次数据</a>　<a href="summary.json">查看分组统计</a></p>
<div><table><tr><th>工况</th><th>初始横偏 / 航向 / 舱高差</th><th>策略</th><th>结果</th><th>时间 s</th><th>径向 mm</th><th>夹角 °</th><th>峰值 N</th><th>最大俯仰 °</th><th>记录</th></tr>''']
for i in cases:
    for g,name in names.items():
        r=find(i,g)
        k=f'{i}-{g}'
        status='通过' if r['success'] else '未通过'
        style='' if r['success'] else ' class="bad"'
        condition=f"{r['y_mm']} mm / {r['yaw_deg']}° / {r['height_mm']} mm"
        metrics=''.join('<td>'+(fmt(r,n) if r['success'] or n in ('max_force_N','pitch_deg') else '—')+'</td>' for n in ('lock_s','lateral_mm','axis_deg','max_force_N','pitch_deg'))
        parts.append(f'<tr{style}><td>{i}</td><td>{condition}</td><td>{name}</td><td><a href="{k}.log">{status}</a></td>{metrics}<td><a href="{k}/mechanism.csv">机构</a>　<a href="{k}/servo.csv">视觉</a></td></tr>')
parts.append('''</table></div><p>径向误差是主动头尖端与舱轴的垂直距离。接触峰值按 100 Hz 日志中三处接触力模长之和计算，未计入约束冲量。锁止须三爪张开再回位，保持至少 0.67 秒且机身俯仰不超过 0.21 rad。未锁止时原始数据保留最接近 31 mm 插入深度时的几何快照，不作为锁止误差。</p>''')
(root/'index.html').write_text(''.join(parts))

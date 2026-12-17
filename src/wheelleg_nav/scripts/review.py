"""Summarize measured trajectories, never substitute a nominal path for measured motion."""
from pathlib import Path
import json
import sys
import xml.etree.ElementTree as ET
import csv
import math
import cv2
import yaml
import numpy as np

root=Path(sys.argv[1])
def read(name):
    return json.loads((root/name).read_text())

def table(name):
    with (root/name).open() as f:
        return list(csv.DictReader(f))

def trajectory(rows,keys):
    return [[float(r['sim_s']),r['stage'],*[round(float(r[k]),5) for k in keys]] for r in rows if float(r['sim_s'])>0]

a=trajectory(table('map.csv'),['x','y','yaw'])
b=trajectory(table('ground_truth.csv'),['ax','ay','ah','bx','by','bh'])
servo=table('servo.csv')
nav=read('nav.json')
plans=read('plans.json')
grid=yaml.safe_load((root/'deck.yaml').read_text())
raw=cv2.imread(str(root/'deck.pgm'),0)
color=np.zeros((*raw.shape,3),np.uint8)
color[raw==0]=[71,49,20]
color[raw==205]=[202,192,170]
color[raw>205]=[244,248,247]
cv2.imwrite(str(root/'map.png'),color)

def length(path):
    return sum(math.dist(i[2:4],j[2:4]) for i,j in zip(path,path[1:]))

from evidence import inspect,load
from coupler import fk,angles
ev=inspect(root)
mech=load(root/'mechanism.csv')
radial_error=ev["lateral_mm"]*.001

cap=[r for r in b if r[1]=='capture'][-1]
carry=[r for r in b if r[1] in ['lock','transfer']]
distances=[math.dist(r[2:4],r[5:7]) for r in carry]
nav_path=[r for r in b if r[1].startswith('goal')]
# Minimum centre-to-obstacle distance using the exact rectangular test fixture.
rough=nav['terrain']=='stairs'
if rough:
    quay=ET.parse(root/'deck.world').find(".//model[@name='quay']")
    fixtures=[[*map(float,v.findtext('pose').split()[:2]),*map(float,v.findtext('geometry/box/size').split()[:2])]
              for v in quay.findall('.//collision') if v.get('name')!='concrete']
def clearance(r):
    x,y=r[2:4]
    if rough:
        return min(math.hypot(max(0,abs(x-cx)-w/2),max(0,abs(y-cy)-h/2)) for cx,cy,w,h in fixtures)
    ds=[x+1.5,6.5-x,y+3,3-y]
    for cx,cy,w,h in [(2.35,.05,1.35,1.65),(.45,2.68,1.3,.64),(4.65,-2.55,1.1,.9),(5.9,2.45,1.2,1.1),(-.98,-2.55,1,.9),(6.46,0,.08,1.35)]:
        ds.append(math.hypot(max(0,abs(x-cx)-w/2),max(0,abs(y-cy)-h/2)))
    for cx,cy in [(-1.08,1.33),(3.38,2.56),(1.54,-2.59),(6.08,-1.93)]:
        ds.append(math.hypot(x-cx,y-cy)-.296)
    return min(ds)

# Calibrate against the actual generated SDF. The white margin is excluded.
panel=ET.parse(root/'peer.sdf')
edge=float(panel.find(".//visual[@name='panel']/geometry/box/size").text.split()[1])
tag_y=[float(e.findtext("pose").split()[1]) for e in panel.findall(".//visual") if e.get("name").startswith('tag')]
tag_side=(max(tag_y)-min(tag_y))*6/5
stats=dict(aruco_side_m=tag_side,panel_side_m=edge,map_size_px=list(raw.shape[::-1]),resolution=grid['resolution'],
    slam_estimated_m=length(a),navigation_actual_m=length(nav_path),
    min_center_clearance_m=min(map(clearance,nav_path)),terminal_radial_error_m=radial_error,mechanism=ev,
    max_center_variation_m=max(distances)-min(distances),
    nav_duration_s=nav_path[-1][0]-nav_path[0][0],visual_duration_s=float(servo[-1]['sim_s'])-float(servo[0]['sim_s']),
    peer_displacement_m=math.dist(b[0][5:7],cap[5:7]),**nav)
checks={'slam':read('map.json')['waypoints']==7 and (raw==0).sum()>100,
        'navigation':all(nav[k]['status']==4 and nav[k]['error_m']<.30 and plans[k] for k in ['goal1','goal2']),
        'clearance':stats['min_center_clearance_m']>.34,
        'visual':nav['tag']==7 and nav['frames']>=5 and nav['start_z_m']>nav['final_z_m'],
        'capture':ev['success'] and nav['latched'] and radial_error<.009 and ev['axis_deg']<7.74,
        'joint_motion':stats['max_center_variation_m']<.009 and .18<nav['travel_a_m']<.31 and .18<nav['travel_b_m']<.31}
# True pitch is checked for the whole run. Audit LQR whenever free.
balance={}
# Recover the acceleration-limited speed setpoint and compare logged wheel
# common mode with -Kx. Equal/opposite steering terms cancel in this check.
coeff=np.loadtxt(root/'coefficient.txt',delimiter=',')
K=np.array([np.polyval(row,.19) for row in coeff]).reshape(2,4)
stats['gains_at_nominal_19cm']=K.tolist()
stats['gains']=K.tolist()
def audit(s):
    refs=s['ref']
    states=np.stack([s['error'],s['pitch'],s['v']-refs,s['rate']])
    gain=np.array([np.polyval(row,s['length']) for row in coeff]).reshape(2,4,-1) if 'length' in s.dtype.names else K[:,:,None]
    residual=(s['tl']+s['tr'])/2+(gain*states).sum(axis=1).mean(axis=0)
    return float(np.max(abs(residual)))
for filename in ['map/survey','nav/survey','nav/peer']:
    f=root/(filename+'_lqr.csv')
    if not f.exists() and filename.startswith('map/'):
        continue
    from footprint import samples as read_log
    samples=read_log(f)
    independent=samples[samples['linked']==0]
    angle=np.rad2deg(samples['true_pitch'])
    balance[filename]=dict(pitch_rmse_deg=float(np.degrees(np.mean((samples['true_pitch']-samples['pitch'])**2)**.5)),
        vo_updates=int(samples['vo_count'][-1]),vo_abs_m=float(abs(samples['dx_vo']).sum()),
        vo_abs_rad=float(abs(samples['dyaw_vo']).sum()),control_residual_Nm=audit(independent),peak_deg=float(abs(angle).max()),free_peak_deg=float(np.degrees(abs(independent["true_pitch"]).max())),rms_deg=float(np.sqrt((angle**2).mean())),
        initial_deg=float(angle[0]),peak_torque_Nm=float(max(abs(independent[k]).max() for k in ('tl','tr'))),
        samples=len(angle),min_base_z_m=float(independent['z'].min()))
    if 'length' in independent.dtype.names:
        balance[filename].update(length_mm=[float(f(independent['length'])*1000) for f in (min,max)],
            k_pitch_range=[float(f(independent['k_pitch'])) for f in (min,max)])
stats['balance']=balance
if (root/'gait.csv').exists():
    from footprint import evaluate
    gait,steps,replay=evaluate(root)
    stats['gait']=gait
    checks['variable_lqr']=all(np.ptp(v['length_mm'])>12 and np.ptp(v['k_pitch_range'])>.04
        for k,v in balance.items() if k.startswith('nav/'))
    def gait_valid(g,feet):
        return (g['cycles']==nav['cycles'] and g['retained'] and g['braced'] and g['wheel_return']
                and all(v['peak_mm']>15 and v['gap_mm']<2 for v in feet))
    if rough:
        desc,landings,return_view=evaluate(root,down=True)
        stats['descent']=desc
        again=inspect(root,'return_')
        stats['second_capture']=again
        checks['trot']=gait_valid(gait,steps) and gait['diagonal_pairs']==42 and gait['min_overlap_s']>.2
        checks['diagonal_support']=all(v['support_gap_mm'] is not None and v['support_gap_mm']<2 for v in steps)
        checks['stairs']=all(l==list(range(1,8)) for l in gait['levels'].values()) and min(gait['final_heights'])>.348
        checks['descent']=all(l==list(range(1,8)) for l in desc['levels'].values()) and max(map(abs,desc['final_heights']))<.002
        turns=[r for r in b if r[1]=='turn']
        locked=[r for r in b if r[1] in ['lock','return_lock']]
        stats['pivot_deg']=[float(np.rad2deg(np.ptp(np.unwrap([r[k] for r in turns])))) for k in (4,7)]
        # Project B-A onto the instantaneous forward axis. The sign must change.
        stats['lead_m']=[(p[5]-p[2])*math.cos(p[4])+(p[6]-p[3])*math.sin(p[4]) for p in (locked[0],locked[-1])]
        checks['swap']=all(165<v<195 for v in stats['pivot_deg']) and stats['lead_m'][0]>.55 and stats['lead_m'][1]<-.55
        checks['recapture']=again['success'] and again['updates']>10 and again['lateral_mm']<9 and np.any(mech['released']*(1-mech['reverse'])) and np.any(mech['reverse']*mech['linked'])
    else:
        desc,landings=gait,steps
    checks['crawl']=gait_valid(desc,landings)
    checks['support']=desc['min_margin_mm']>0 and all(v['support_gap_mm'] is not None and v['support_gap_mm']<2 for v in landings)
checks['upright']=len(balance)>=2 and all(.5<v['free_peak_deg']<12 and v['peak_deg']<(23 if rough else 12) and v['min_base_z_m']>-.01 and
    v['peak_torque_Nm']>.01 and v["control_residual_Nm"]<.0001 and v["samples"]>1000 for v in balance.values())
checks['release']=ev['released'] and nav['separated_m']>.76
checks['fusion']=ev['updates']>10 and all(item['pitch_rmse_deg']<.3 for item in balance.values()) and all(
    balance[k]['vo_updates']>0 and balance[k]['vo_abs_m']>0 for k in ['map/survey','nav/survey'])
res=[]
for row in mech[::5]:
    orientation=fk(np.array([row[k] for k in ('q1','q2','q3')]))
    err=angles(orientation)-np.array([row[k] for k in ('roll','pitch','yaw')])
    res.append(np.linalg.norm(err))
ev['fk_rms_deg']=float(np.degrees(np.mean(np.square(res))**.5))
checks['closed_chains']=ev['fk_rms_deg']<1 and ev['max_motor_deg']>.3 and ev['head_swing_deg']>.3
stats['solver_warnings']={name:(root/name).read_text(errors='ignore').count('LCP internal error')
                        for name in ('map_launch.log','nav_launch.log') if (root/name).exists()}
stats['checks']={k:bool(v) for k,v in checks.items()}
(root/'metrics.json').write_text(json.dumps(stats,indent=2))
print(stats['checks'])
files={k:sorted([float(p.stem.split('_')[1]) for p in (root/'frames').glob(k+'_*.jpg')]) for k in ('map','nav','side')}
telemetry=[]
for row in b:
    j=np.searchsorted(mech['time'],row[0],side='right')-1
    r=mech[max(j,0)]
    telemetry.append([*[round(float(np.degrees(r[k])),2) for k in ['q1','q2','q3']],
        *[round(max(0.,float(r[k]*1000)),2) for k in ['j1','j2','j3']],
        round(float(r['depth']*1000),1),int(r['linked']),int(r['released'])])
data=dict(a=a,b=b,telemetry=telemetry,files=files,origin=grid['origin'],resolution=grid['resolution'],stats=stats,
          plans=[plans['goal1'][0],plans['goal2'][0]])
if (root/'gait.csv').exists():
    from gait_view import export
    export(root,replay,stats)
    if rough:export(root,return_view,stats,down=True)
page=Path(__file__).with_name('review.html').read_text()
if not all(checks.values()):
    failed=', '.join(k for k,v in checks.items() if not v)
    page=page.replace('<main>',f'<main><section style="background:#ffe5cd;color:#893521">未通过的检查项　{failed}　｜　详见 metrics.json</section>')
if 'gait' in stats:
    page=page.replace('<!--gait-->', '<section style="margin-bottom:16px"><h3>四足轮换 · 实测轮心轨迹与重心</h3><a href="walk.html">打开步态回放 ↗</a><a href="footsteps.csv">逐步数据 ↗</a><img src="gait.png"></section>')
    if (root/'stride.png').exists():
        img='stairs' if nav['terrain']=='stairs' else 'pair'
        page=page.replace('<!--views-->',f'<div class="grid"><section><h3>合体迈步 · 记录位姿重建</h3><img src="stride.png"></section><section><h3>试验区</h3><img src="{img}.png"></section></div><!--views-->')
    if nav['terrain']=='stairs':
        page=page.replace('海洋装备舱','室外港区').replace('装备舱 · SDF 剖视渲染','港区 · SDF 渲染')
        page=page.replace('<button data-step="crawl_RR">07　四足迈步</button>', '<button data-step="trot_RR+FL">07　对角上楼</button><button data-step="turn">08　平台转身</button><button data-step="return_visual">09　反向对接</button><button data-step="down_RR">10　慢步下楼</button>').replace('08　解锁分离','11　解锁分离')
        page=page.replace('四足轮换 · 实测轮心轨迹与重心','对角上楼 · 实测轮心轨迹').replace('<!--views-->','<section><h3>平台换向与返程</h3><a href="return_walk.html">慢步下楼回放 ↗</a><a href="return_steps.csv">落点记录 ↗</a><div class="grid"><img src="return_acquire.png"><img src="return_align.png"></div><img src="descent.png"></section><!--views-->')
if rough:
    optional=''
    if (root/'mission.mp4').exists():
        optional+='<section><h3>港区全程 · 记录重建与实测相机</h3><video controls style="width:100%" src="mission.mp4"></video></section>'
    if (root/'harbor.png').exists():
        optional+='<section><h3>港区俯瞰 · SDF 离线渲染</h3><a href="harbor.png"><img src="harbor.png"></a></section>'
    if (root/'descending_ray.png').exists() and (root/'stride_ray.png').exists():
        optional+='<div class="grid"><section><h3>Trot 上楼 · B 领队</h3><a href="stride_ray.png"><img src="stride_ray.png"></a></section><section><h3>慢步下楼 · A 领队</h3><a href="descending_ray.png"><img src="descending_ray.png"></a></section></div>'
    page=page.replace('<!--gait-->',optional+'<!--gait-->') if '<!--gait-->' in page else page.replace('<div class="numbers"',optional+'<div class="numbers"')
if (root/'receiver.png').exists():
    page=page.replace('<!--views-->','''<div class="grid" style="margin-bottom:16px"><section><h3>被动端与标记 · SDF 渲染</h3><img src="receiver.png"></section><section><h3>前视相机 · 首次识别</h3><img src="acquire.png"></section></div><!--views-->''')
if all((root/f).exists() for f in ['assembly.png','room.png']):
    page=page.replace('<!--views-->','<div class="grid" style="margin-bottom:16px"><section><h3>装备舱 · SDF 剖视渲染</h3><a style="padding:0;border:0" href="room.png"><img src="room.png"></a></section><section><h3>主动端 · 按总装参考图重建</h3><a style="padding:0;border:0" href="assembly.png"><img src="assembly.png"></a></section></div>')
(root/'index.html').write_text(page.replace('/*RUN_DATA*/',json.dumps(data)))

if not all(checks.values()):
    raise RuntimeError('Inspection did not pass, see metrics.json')

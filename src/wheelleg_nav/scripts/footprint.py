"""Independent gait audit, using dynamic body and wheel centres, not setpoints."""
import csv
import json
import sys
import numpy as np
from pathlib import Path
from terrain import EDGE,RISE,PITCH,N,START,ground
from gait import ORDER,NAMES,DIAG

def samples(path):
    with path.open() as source:
        fields=next(source).strip().split(',')
        fmt=[(k, 'U12' if k=='foot' else 'f8') for k in fields]
        return np.atleast_1d(np.loadtxt((s for s in source if s.endswith('\n')),delimiter=',',dtype=fmt))

def margin(p,q):
    """Signed minimum distance from projection p to edges of triangle q."""
    d=np.roll(q,-1,axis=1)-q
    def cross(a,b):return a[...,0]*b[...,1]-a[...,1]*b[...,0]
    area=cross(d[:,0],d[:,1])
    return np.min(cross(d,p[:,None,:]-q)*np.sign(area[:,None])/np.linalg.norm(d,axis=-1),axis=1)

def evaluate(root,save=True,down=False):
    stem='descent' if down else 'gait'
    plan=samples(root/(stem+'.csv'))
    trot='+' in plan['foot'][0]
    t=plan['sim_s']
    def at(m,stamp,key):
        return np.interp(t,m[stamp],m[key])
    legs=[]
    telemetry=[]
    m=samples(root/'mechanism.csv')
    for name in (['peer','survey'] if down else ['survey','peer']):
        a=samples(root/'nav'/(name+'_lqr.csv'))
        telemetry.append(a)
        for k in 'LR':
            legs.append([at(a,'sim_s','w'+axis+k) for axis in 'xyz'])
    xyz=np.array(legs).transpose(2,0,1)
    com=np.array([at(m,'time','com'+c) for c in 'xy']).T
    z=xyz[:,:,2]-.065
    gap=z-ground(xyz[:,:,0])
    # Geometric clearance to *both* the horizontal tread and its vertical edge.
    clearance=gap.copy()
    for i in range(N):
        edge=EDGE+i*PITCH
        dz=np.maximum(0,xyz[:,:,2]-(i+1)*RISE)
        clearance=np.minimum(clearance,np.hypot(np.minimum(xyz[:,:,0]-edge,0),dz)-.065)
    # A wheel may rest against the lip of a step before its centre is over
    # the tread. Report radial separation separately from the vertical gap.
    times=[]
    margins=[]
    steps=[]
    pairs=[]
    for c in np.unique(plan['cycle']):
        ix=plan['cycle']==c
        if max(plan['phase'][ix])<(3.59 if trot else 7.47):continue
        for j,group in enumerate(DIAG if trot else [(f,) for f in ORDER]):
            active=ix&(plan['foot']=='+'.join(NAMES[i] for i in group))
            support=[i for i in range(4) if i not in group]
            lift=active&np.all(clearance[:,group]>.005,axis=1)
            if trot:
                pairs.append(float(np.sum(np.diff(t,prepend=t[0])[lift])))
                times.extend(t[active])
                margins.extend(clearance[active][:,group].min(axis=1))
            else:
                mm=margin(com[lift],xyz[lift][:,support,:2])
                margins.extend(mm)
                times.extend(t[lift])
            land=np.flatnonzero(active)[-1]
            for f in group:
                steps.append(dict(cycle=int(c),foot=NAMES[f],peak_mm=round(float(clearance[active,f].max()*1000),2),
                    margin_mm=None if trot or not len(mm) else round(float(mm.min()*1000),2),
                    support_gap_mm=round(float(abs(clearance[lift][:,support]).max()*1000),2) if lift.any() else None,
                    landing_x=round(float(xyz[land,f,0]),4),
                    landing_z=round(float(z[land,f]),4),
                    radial_gap_mm=round(float(abs(clearance[land,f])*1000),3),
                    gap_mm=round(float(abs(gap[land,f])*1000),3)))
    levels={}
    for foot in NAMES:
        hits={round(s['landing_z']/RISE) for s in steps if s['foot']==foot and s['landing_x']>=EDGE and s['gap_mm']<2}
        levels[foot]=sorted(hits&set(range(1,N+1)))
    roll=max(np.max(abs(at(a,'sim_s','roll'))) for a in telemetry)
    # Separately check what the controller asked of each two-link leg.
    # A saturated command can leave a wheel in the air at touchdown.
    reach=np.stack([np.hypot(plan['x'+k],plan['h'+k]) for k in NAMES])
    peak_foot,peak_sample=np.unravel_index(reach.argmax(),reach.shape)
    stats=dict(cycles=len(steps)//4,swings=len(steps),distance_m=float(com[-1,0]-com[0,0]),
       max_command_mm=float(reach.max()*1000),max_command_foot=NAMES[peak_foot],
       max_command_cycle=int(plan['cycle'][peak_sample]),
       overreach_samples=int(np.count_nonzero(reach>.294)),
       max_landing_gap_mm=max((r['gap_mm'] for r in steps),default=None),
       max_support_gap_mm=max((r['support_gap_mm'] for r in steps if r['support_gap_mm'] is not None),default=None),
       min_margin_mm=float(min(margins)*1000) if margins and not trot else None,
       diagonal_pairs=sum(v>0 for v in pairs),min_overlap_s=min(pairs,default=None),
       inside_pct=float(100*np.mean(np.array(margins)>0)) if margins and not trot else None,
       max_roll_deg=float(np.degrees(roll)),levels=levels,final_heights=z[-1].tolist(),
       braced=bool(np.all(at(m,'time','braced')>.5)),retained=bool(np.all(at(m,'time','linked')>.5)),
       wheel_return=all(a['brake'][-1]==0 and max(a['brake'])==1 for a in telemetry))
    if save and steps:
        with open(root/('return_steps.csv' if down else 'footsteps.csv'),'w') as f:
            w=csv.DictWriter(f,fieldnames=steps[0].keys())
            w.writeheader()
            w.writerows(steps)
        (root/(stem+'.json')).write_text(json.dumps(stats,indent=2))
    return stats,steps,(plan,xyz,com,np.asarray(times),np.array(margins))
if __name__=='__main__':
    print(evaluate(Path(sys.argv[1]))[0])

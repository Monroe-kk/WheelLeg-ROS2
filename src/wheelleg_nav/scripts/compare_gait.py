"""Summarise the independently launched post-capture controls."""
import sys
from pathlib import Path
import json
import csv
import numpy as np

def probe(folder):
    def rows(name):
        with (folder/name).open() as f:return list(csv.DictReader(f))
    motion=[r for r in rows('ground_truth.csv') if r['stage'].startswith(('crawl_','trot_','wheel_test'))]
    if not motion:raise ValueError(f'{folder} did not reach the lane')
    t0,t1=[float(motion[k]['sim_s']) for k in (0,-1)]
    peak=roll=0.
    for name in ['survey','peer']:
        a=np.genfromtxt(folder/'nav'/(name+'_lqr.csv'),names=True,delimiter=',')
        a=a[(a['sim_s']>=t0)&(a['sim_s']<=t1)]
        peak=max(peak,float(np.degrees(abs(a['true_pitch']).max())))
        roll=max(roll,float(np.degrees(abs(a['roll']).max())))
    joints=[r for r in rows('mechanism.csv') if t0<=float(r['time'])<=t1]
    log=(folder/'trial_launch.log').read_text(errors='ignore')
    reason=json.loads((folder/'failure.json').read_text())['error'] if (folder/'failure.json').exists() else None
    return dict(run=folder.name,braced=all(r['braced']=='1' for r in joints),latched=all(r['linked']=='1' for r in joints),
        duration_s=round(t1-t0,2),start_x=float(motion[0]['bx']),max_x=max(float(r['bx']) for r in motion),
        end_x=float(motion[-1]['bx']),peak_pitch_deg=peak,peak_roll_deg=roll,stop=reason,
        last_phase=motion[-1]['stage'],ode_messages=log.count('LCP internal error'))

if __name__=='__main__':
    folder=Path(sys.argv[1])
    data=[probe(Path(f)) for f in sys.argv[2:]]
    (folder/'controls.json').write_text(json.dumps(data,indent=2))
    print(json.dumps(data,indent=2))

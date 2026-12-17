"""Audit actual physics telemetry, independently from ROS status messages."""
import json
from pathlib import Path
import numpy as np

def load(path):
    with path.open() as f:
        fields=f.readline().strip().split(',')
        return np.atleast_1d(np.loadtxt(f,delimiter=',',dtype=[(v,'f8') for v in fields]))

def inspect(root,prefix=''):
    root=Path(root)
    m=load(root/'mechanism.csv')
    servo=load(root/(prefix+'servo.csv'))
    if not len(servo):raise ValueError('no vision')
    m=m[m['time']>=servo['sim_s'][0]]
    ids=np.where(m['linked']>0)[0]
    at=int(ids[0]) if len(ids) else int(np.argmin(abs(m['depth']-.031)))
    sample=m[at]
    pre=m[:at+1]
    peaks=np.array([max(pre[k]) for k in ('j1','j2','j3')])
    closed=np.array([sample[k] for k in ('j1','j2','j3')])
    held=m[(m['time']>=sample['time'])&(m['time']<=sample['time']+.75)]
    pitch=0.
    for name in ('survey','peer'):
        log=load(root/'nav'/(name+'_lqr.csv'))
        within=(log['sim_s']>=servo['sim_s'][0])&(log['sim_s']<=sample['time']+.75)
        pitch=max(pitch,max(abs(log['true_pitch'][within])))
    spring=bool(len(ids) and min(peaks)>.002 and max(closed)<.0025 and max(pre['force'])>0
        and held['time'][-1]-sample['time']>.67 and np.all(held['linked']) and pitch<.21)
    return dict(success=spring,lock_s=float(sample['time']-servo['sim_s'][0]) if spring else None,
        lateral_mm=float(1e3*np.hypot(sample['ey'],sample['ez'])),axis_deg=float(np.degrees(sample['angle'])),
        depth_mm=float(sample['depth']*1000),max_force_N=float(max(pre['force'])),
        pitch_deg=float(np.degrees(pitch)),jaw_open_mm=(1000*peaks).tolist(),jaw_at_capture_mm=(1000*closed).tolist(),
        max_motor_deg=float(np.degrees(max(max(abs(pre[k])) for k in ('q1','q2','q3')))),
        head_swing_deg=float(np.degrees(max(np.hypot(pre['pitch'],pre['yaw'])))),
        updates=int(max(servo['updates'])),frames=len(servo),
        released=bool(len(ids) and m['released'][-1] and not m['linked'][-1] and m['depth'][-1]<-.12),
        end_gap_m=float(-m['depth'][-1]))
if __name__=='__main__':
    import sys
    for path in sys.argv[1:]:print(path,json.dumps(inspect(path),indent=2))

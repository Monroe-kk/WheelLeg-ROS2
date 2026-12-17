"""Paired, isolated near-field Gazebo runs. Never discard a failed attempt."""
from pathlib import Path
import os,subprocess as sp,sys,math,json,csv,time
from evidence import inspect

# A lateral position [mm], yaw [deg], B socket height adjustment [mm].
cases=[(0,0,0),(-23,2.6,6),(40,-3.7,-8),(-50,1.7,10)]
groups=['fixed','visual','fusion']
def compare(root):
    root.mkdir(parents=True)
    rows=[]
    for case,(y,a,h) in enumerate(cases):
        for mode in groups[case%3:]+groups[:case%3]:
            key=f'{case+1}-{mode}'
            out=root/key
            print('Running',key,y,a,h,flush=True)
            env=dict(os.environ,RR_Y=str(y*.001),RR_YAW=str(math.radians(a)),RR_HEIGHT=str(h*.001))
            env.pop('RR_CYCLE',None)
            with open(root/(key+'.log'),'w') as f:
                result=sp.run([sys.executable,str(Path(__file__).with_name('run.py')),'--trial',mode,'--out',str(out)],
                            stdout=f,stderr=sp.STDOUT,env=env)
            row=dict(case=case+1,group=mode,y_mm=y,yaw_deg=a,height_mm=h,success=False,exit_code=result.returncode)
            try:
                row.update(inspect(out))
                row['success']=bool(row['success'] and not result.returncode)
                if (out/'failure.json').exists():
                    row['error']=json.loads((out/'failure.json').read_text())['error']
            except Exception as exc:
                row.update(error=str(exc))
            rows.append(row)
            print(row,flush=True)
            (root/'results.json').write_text(json.dumps(rows,indent=2))
            with open(root/'results.csv','w') as f:
                w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
                w.writeheader()
                w.writerows(rows)
    sp.run([sys.executable,str(Path(__file__).with_name('score.py')),str(root)],check=True)
if __name__=='__main__':
    compare(Path('runs')/time.strftime('compare-%Y%m%d-%H%M%S') if len(sys.argv)==1 else Path(sys.argv[1]))

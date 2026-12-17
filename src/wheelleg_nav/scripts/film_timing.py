"""Frame timing shared by the 24 fps film and its offline chapter buttons."""
import csv
from math import ceil

FPS=24
MAP_SPEED=9
NAV_SPEED=6
STAGES=[
    ('visual',2,'01    首尾对接    /    A 机接近 B 机'),
    ('transfer',2,'02    双机联动    /    轮式接近楼梯'),
    ('trot_',6,'03    Trot 上楼    /    右后 + 左前，左后 + 右前'),
    ('parking',2,'04    平台换向    /    解锁、分开、原地转身'),
    ('return_visual',2,'05    交换前后队    /    B 机识别并接近 A 机'),
    ('down_',9,'06    慢步下楼    /    右后、左前、左后、右前'),
    ('unlock',1.5,'07    回到地面    /    释放并分离')]

def chapters(folder):
    with (folder/'map.csv').open() as f:
        scan=[float(r['sim_s']) for r in csv.DictReader(f)]
    with (folder/'ground_truth.csv').open() as f:
        rows=[(float(r['sim_s']),r['stage']) for r in csv.DictReader(f)]
    starts=[next(t for t,label in rows if label.startswith(key)) for key,_,_ in STAGES]
    starts.append(rows[-1][0])
    last_nav=max(t for t,_ in rows if t<starts[0])
    frame=ceil((scan[-1]-scan[0])/(MAP_SPEED/FPS))
    yield '激光建图',0.
    yield 'Nav2 绕障',frame/FPS
    frame+=ceil((last_nav-rows[0][0])/(NAV_SPEED/FPS))
    for j,(_,speed,title) in enumerate(STAGES):
        yield title.split('/')[0][2:].strip(),frame/FPS
        t=starts[j]
        while t<starts[j+1]:
            t+=speed/FPS
            frame+=1

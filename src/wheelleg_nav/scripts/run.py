"""Run each phase in a separate Gazebo instance with a fresh odometry origin."""
import argparse
import os
from pathlib import Path
import signal
import socket
import subprocess as sp
import time
from urllib.parse import urlparse

parser=argparse.ArgumentParser()
parser.add_argument('--gui',action='store_true',help='Open Gazebo Classic viewer')
parser.add_argument('--rviz',action='store_true',help='Show Nav2 in RViz')
parser.add_argument('--map-from',type=Path,help='Reuse deck.yaml and deck.pgm from an earlier run')
parser.add_argument('--trial',choices=['fixed','visual','fusion'],help='Run close-range experiment only')
parser.add_argument('--map-only',action='store_true')
parser.add_argument("--solo",action="store_true",help="Single LQR vehicle vs. first stair")
parser.add_argument('--probe',choices=['wheels','free','rigid'],help='Short post-docking control experiment in the obstacle lane')
parser.add_argument('--rough',action='store_true',help='Outdoor cargo pier with a seven-step round trip')
parser.add_argument('--out',type=Path)
args=parser.parse_args()
if args.solo:
    args.rough=True
    args.trial="fusion"
    os.environ["SOLO"]="1"
if args.probe:
    args.rough=True
    args.trial='fusion'
    os.environ.update(RR_CYCLE='1',GAIT_LINK=args.probe,GAIT_PROBE='1')
if args.rough:os.environ['ROUGH']='1'
if args.trial:os.environ['RR_TRIAL']=args.trial
root=args.out.resolve() if args.out else Path.cwd()/'runs'/time.strftime('%Y%m%d-%H%M%S')
root.mkdir(parents=True)
(root.parent/'COLCON_IGNORE').touch()
print('实验数据',root,flush=True)

def run(*cmd,log=None):
    if log:
        with open(root/log,'w') as f:
            sp.run(cmd,check=True,stdout=f,stderr=sp.STDOUT)
    else:
        sp.run(cmd,check=True)

def stop(p):
    # ros2 launch can exit while gzserver is still writing to the run.
    # Track the private process group until all of its children have exited.
    for sig,timeout in [(signal.SIGINT,12),(signal.SIGTERM,5),(signal.SIGKILL,3)]:
        try:
            if sig==signal.SIGINT:
                p.send_signal(sig)
            else:
                os.killpg(p.pid,sig)
            end=time.monotonic()+timeout
            while time.monotonic()<end:
                p.poll()
                os.killpg(p.pid,0)
                time.sleep(.2)
        except ProcessLookupError:
            p.wait(timeout=3)
            return
    raise RuntimeError('Gazebo process group did not stop')


def phase(mode):
    run('ros2','run','wheelleg_nav','scene.py',str(root))
    port=urlparse(os.environ['GAZEBO_MASTER_URI']).port
    with socket.socket() as s:
        if s.connect_ex(('127.0.0.1',port))==0:
            raise RuntimeError('Gazebo already running. Choose another LAB_DOMAIN.')
    print('启动',mode,flush=True)
    with open(root/(mode+'_launch.log'),'w') as f:
        p=sp.Popen(['ros2','launch','wheelleg_nav','lab.launch.py','root:='+str(root),
                    'mode:='+mode,'gui:='+str(args.gui).lower(),'rviz:='+str(args.rviz).lower()],
                   stdout=f,stderr=sp.STDOUT,start_new_session=True)
        try:
            if mode=='nav':
                run('ros2','run','wheelleg_nav','activate.py',log='activation.log')
            run('ros2','run','wheelleg_nav','mission.py',mode,str(root),
                '--ros-args','-p','use_sim_time:=true')
            if mode=='map':
                run('ros2','run','nav2_map_server','map_saver_cli','-f',str(root/'deck'),
                    '--ros-args','-p','use_sim_time:=true','-p','save_map_timeout:=10.0',log='save.log')
            if args.gui:
                time.sleep(4)
        except KeyboardInterrupt:
            print('收到中止请求，正在关闭本轮仿真。',flush=True)
            raise SystemExit(130)
        finally:
            # Keep the launch cleanup intact even on a repeated Ctrl+C.
            old_handler=signal.signal(signal.SIGINT,signal.SIG_IGN)
            try:
                stop(p)
            finally:
                signal.signal(signal.SIGINT,old_handler)
    time.sleep(1)


if args.trial:
    (root/'deck.yaml').touch()
    phase("trial")
    if args.solo:
        from stair_controls import measure
        import json
        result=measure(root,'survey')
        (root/'single.json').write_text(json.dumps(result,indent=2))
        print(result)
        raise SystemExit(0)
    from evidence import inspect
    import json
    report=inspect(root)
    (root/"trial_metrics.json").write_text(json.dumps(report,indent=2))
    sys_exit=0 if report["success"] else 2
    raise SystemExit(sys_exit)
if args.map_from:
    import shutil
    for item in ['deck.pgm','deck.yaml','map.csv','map.json','start.png']:
        shutil.copy2(args.map_from/item,root/item)
    for item in ['map_launch.log','save.log']:
        if (args.map_from/item).exists():
            shutil.copy2(args.map_from/item,root/item)
    (root/'mapping_source.txt').write_text(str(args.map_from)+'\n')
    if (args.map_from/'map').exists():
        shutil.copytree(args.map_from/'map',root/'map',dirs_exist_ok=True)
    for frame in (args.map_from/'frames').glob('map_*.jpg'):
        (root/'frames').mkdir(exist_ok=True)
        shutil.copy2(frame,root/'frames'/frame.name)
else:
    phase("map")
if args.map_only:raise SystemExit(0)
phase('nav')
if os.environ.get('DISPLAY'):
    # Supplementary views do not take part in physics or control.
    import importlib.util
    if importlib.util.find_spec('vtk'):
        sp.run(['python3',str(Path(__file__).with_name('showcase.py')),str(root)],
               env=dict(os.environ,LIBGL_ALWAYS_SOFTWARE='1',LP_NUM_THREADS='2'))
review=sp.run(['python3',str(Path(__file__).with_name('review.py')),str(root)])
run('python3',str(Path(__file__).with_name('plot_run.py')),str(root))
if review.returncode:
    print('有检查项未通过，请查看',root/'metrics.json')
    raise SystemExit(review.returncode)
print('验收完成',root/'index.html')

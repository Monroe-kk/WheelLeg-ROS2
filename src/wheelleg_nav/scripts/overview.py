"""Build a local entry page for both replays, including optional controls."""
from pathlib import Path
import sys
import csv
from film_timing import chapters
import json
from html import escape

def main(base,rough):
    folder=base.parent
    if rough.parent!=folder:raise ValueError('Expected two sibling run directories')
    def card(path,title):
        s=json.loads((path/'metrics.json').read_text())
        d=escape(path.name)
        g=s['gait']
        fail=[k for k,v in s['checks'].items() if not v]
        result='未通过 · '+', '.join(fail) if fail else f"通过 {len(s['checks'])} 项检查"
        detail=f"前移 {g['distance_m']:.2f} m　·　{g['swings']} 次迈步　·　最小支撑余量 {g['min_margin_mm']:.1f} mm" if path==base else f"上楼 {g['diagonal_pairs']} 次对角抬腿　·　下楼 {s['descent']['swings']} 次单足迈步"
        still=next((name for name in ('stride_ray.png','stride.png','routes.png','map.png') if (path/name).is_file()),'map.png')
        detail+=f"<br>Nav2 行驶 {s['navigation_actual_m']:.2f} m　·　会合点误差 {s['goal2']['error_m']*100:.1f} cm"
        back=f'<a href="{d}/return_walk.html">下楼回放</a>' if path==rough else ''
        return f"""<article>
        <a href="{d}/walk.html"><img src="{d}/{still}" alt="记录位姿重建"></a>
        <div><small>{result}</small><h2>{title}</h2>
        <p>{detail}</p>
        <nav><a class="action" href="{d}/walk.html">迈步回放</a>{back}<a href="{d}/index.html">建图与导航</a><a href="{d}/metrics.json">实测数据</a></nav></div></article>"""
    page="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
    <title>轮腿机器人 · 仿真实验入口</title><style>
    *{box-sizing:border-box}body{margin:0;background:#edf3f4;color:#17344a;font:16px system-ui,sans-serif}
    header{background:#132d41;color:#fff;padding:38px max(4vw,calc(50vw - 575px)) 65px}
    main{width:min(92%,1150px);margin:-34px auto 50px}h1{font-size:clamp(24px,3.3vw,38px);margin:.36em 0}h2{font-size:23px;margin:6px 0}p{margin:8px 0 18px;line-height:1.72}small{letter-spacing:.06em;color:#07736d;font-weight:650}header small{color:#8fd3ca}
    section{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(415px,100%),1fr));gap:20px}article,aside{background:white;border-radius:17px;overflow:hidden;box-shadow:0 2px 7px #1c476214}
    article div,aside{padding:24px}aside{margin-top:20px}img{display:block;width:100%}article img{aspect-ratio:1.76;object-fit:cover}nav{display:flex;gap:15px;align-items:center;flex-wrap:wrap}a{color:#086965;text-decoration:none;font-weight:600}a:hover{text-decoration:underline}.action{background:#06756e;color:#fff;border-radius:9px;padding:11px 18px}footer{font-size:14px;line-height:1.8;margin:20px;color:#4a6473}
    button{border:1px solid #c6dada;background:#f3faf9;color:#075c56;font:inherit;font-weight:600;cursor:pointer;border-radius:7px;padding:7px 11px}button:hover,button:focus-visible{background:#cdeae6}video{display:block;border-radius:10px;margin:16px 0}#tabs{gap:9px}h2+p{margin-bottom:16px}article img{object-fit:contain;background:#e6edef}
    </style><header><small>哈尔滨工程大学　 /　 未来技术学院　 /　 康纭瑞</small><h1>海洋装备舱巡检与双机合体越障</h1>
    激光建图　·　Nav2 导航　·　视觉首尾对接　·　轮足切换</header><main><section>"""
    page+=card(base,'01　装备舱 · 平地轮足切换')+card(rough,'02　室外港区 · 七级台阶往返')+'</section>'
    if (rough/'mission.mp4').exists():
        jumps=''.join(f'<button data-seek="{stamp:.4f}">{label}</button>' for label,stamp in chapters(rough))
        poster='stride_ray.png' if (rough/'stride_ray.png').exists() else 'map.png'
        page+=f"""<aside><h2>港区全程 · 从激光建图到下楼分离</h2>
        <video controls playsinline preload="metadata" id="film" style="width:100%" poster="{rough.name}/{poster}" src="{rough.name}/mission.mp4"></video>
        <nav id="tabs">{jumps}</nav>
        <p>点选上方步骤可直接跳转。建图和导航使用最终栅格图与 Gazebo 前视相机画面。对接和步态按记录的车身、关节、轮心与轮速重建，隐藏近侧护栏，简化部分连杆及卡扣。各段均标有播放倍速。</p></aside>"""
        page+="""<script>
        const film=document.getElementById('film');
        document.querySelectorAll('#tabs button').forEach(b=>b.onclick=()=>{
          film.currentTime=Number(b.dataset.seek)+.05;
          film.play().catch(()=>film.focus());
        });
        </script>"""
    if (rough/'return_steps.csv').is_file():
        with (rough/'return_steps.csv').open() as f:
            steps=list(csv.DictReader(f))
        landing=max(float(x['gap_mm']) for x in steps)
        support=max(float(x['support_gap_mm']) for x in steps if x['support_gap_mm'])
        desc=json.loads((rough/'descent.json').read_text())
        reach=f"腿长指令峰值为 {desc['max_command_mm']:.1f} mm，控制器上限为 294 mm。" if 'max_command_mm' in desc else ''
        page+=f"""<aside><h2>下楼时，另外三只轮足稳不稳？</h2>
        <p>右后 → 左前 → 左后 → 右前。抬腿期间，支撑轮与台阶的最大间隙为 {support:.2f} mm。
        {len(steps)} 次迈步结束时的最大落脚间隙为 {landing:.2f} mm。两项检查都要求小于 2 mm。{reach}</p>
        <p>重心投影距支撑三角形最近边的最小有符号距离为 {desc['min_margin_mm']:.2f} mm，正值表示投影在三角形内。这里根据轮心位置计算，没有测量轮胎受力。</p>
        <nav><a href="{rough.name}/return_walk.html">查看支撑三角形</a><a href="{rough.name}/return_steps.csv">逐步数据</a><a href="{rough.name}/descent.png">下楼曲线</a></nav></aside>"""
    if all((rough/f).exists() for f in ('stride_ray.png','turn_ray.png','redock_ray.png','descending_ray.png')):
        s=json.loads((rough/'metrics.json').read_text())
        page+='<aside><h2>平台换向 · 从 B 机领队到 A 机领队</h2>'
        page+=f"<p>两机原地转向 {s['pivot_deg'][0]:.1f}°、{s['pivot_deg'][1]:.1f}°。两次锁紧的径向偏差分别为 {s['mechanism']['lateral_mm']:.2f} mm 和 {s['second_capture']['lateral_mm']:.2f} mm。下楼后两车中心相距 {s['separated_m']:.2f} m。</p><section>"
        for stem,caption in [('stride','01　上楼 · 右后与左前同时迈步'),('turn','02　登顶 · 解锁后分别转向'),('redock','03　换队 · B 机前端对接 A 机尾部'),('descending','04　下楼 · 四条腿轮流迈步')]:
            link=f'{rough.name}/{stem}_ray.png'
            page+=f'<article><a href="{link}"><img src="{link}" alt="{caption}"></a><div>{caption}</div></article>'
        page+='</section><p>根据实测机身及轮足位置离线渲染，轮毂花纹与对接机构小件使用参考角度。</p></aside>'
    if (rough/'stair_controls.json').exists():
        test=json.loads((rough/'stair_controls.json').read_text())
        page+=f'<aside><h2>相同台阶上的三种走法</h2><img src="{rough.name}/controls.png" alt="第一级台阶的轮心实测">'
        for key,desc in [('single','单机双轮'),('coupled_wheels','合体轮式')]:
            r=test[key]
            status='越过第一级' if r['both_wheels_cross'] else '没有越过第一级'
            page+=f"<p>{desc}　{status}，轮底最高 {r['max_tyre_height_mm']:.1f} mm，最大俯仰 {r['peak_pitch_deg']:.1f}°。</p>"
        page+=f'<p>合体步态的四个轮底最终高度为 '+ '、'.join(f"{h*1000:.1f}" for h in test['coupled_gait']['final_heights']) +f' mm。各模式起步距离与控制速度不同，各试一次。</p><a href="{rough.name}/stair_controls.json">查看数据 ↗</a></aside>'
        if test.get('prior_trials'):
            counts='、'.join(str(v['ode_messages']) for v in test['prior_trials'])
            page+=f"<aside>补充测试中，合体纯轮式以 0.18 和 0.10 m/s 持续顶阶，ODE 分别报告 {counts} 次求解警告。上表的合体轮式数据采用测距停车复测，记录到 {test['coupled_wheels']['ode_messages']} 次求解警告。</aside>"
    if (rough/'harbor.png').exists():
        page+=f'<aside><h2>室外港区 · 场景模型离线渲染</h2><a href="{rough.name}/harbor.png"><img src="{rough.name}/harbor.png"></a></aside>'
    if (base/'legs.png').exists():
        page+=f'<aside><a href="{base.name}/legs.png"><img src="{base.name}/legs.png" alt="腿部对照图"></a></aside>'
    page+='<footer>Gazebo 仿真记录。封面使用记录位姿重建，步态页绘制轮心轨迹。台阶单级高 50 mm、深 200 mm，按已知尺寸规划落脚点。机械制动采用理想刚性约束。实物承载能力需另行验证。</footer></main></html>'
    (folder/'轮腿仿真入口.html').write_text(page)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))

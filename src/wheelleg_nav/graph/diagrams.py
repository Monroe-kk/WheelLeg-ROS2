#!/usr/bin/env python3
"""Audit captured ROS endpoints and lay out selected rqt_graph paths. Standard library only."""
import argparse
import hashlib
from html import escape
import json
from pathlib import Path
import sys

# A path specification is a filter, never a fallback when a connection is absent.
# Group only consecutive identical labels. For each gap, only 1:1, 1:N or N:1
# connections are allowed, so all branches stay inside disjoint vertical bands.
BOARDS = [
    ('mapping', 'map', '激光建图', ['map', 'scan'],
     '先看 /scan 的两个去向。建图节点用它更新栅格，任务节点同时检查近障距离。'
     '沿 /cmd_vel 和 /odom 读完最后两行，就能看到巡测时的速度指令和里程反馈。',
     """
/lidar_ros             /scan_raw                   /lidar_mask
/lidar_mask            /scan                       /slam_toolbox
/lidar_mask            /scan                       /inspection
/slam_toolbox          /map                        /inspection
/inspection            /cmd_vel                    /drive
/drive                 /odom                       /inspection
"""),
    ('stereo', 'map', '双目与里程计', ['stereo'],
     '左相机图像分给任务节点和双目里程计。双目节点按时间戳配对左右图像，估计运动。'
     '/drive 检查视觉增量后修正里程计，/lidar_mask 用腿部反馈更新连杆坐标变换。',
     """
/camera_ros            /wheelleg_camera/image_raw  /inspection
/camera_ros            /wheelleg_camera/image_raw  /stereo_odometry
/right_camera_ros      /right_camera/image_raw     /stereo_odometry
/stereo_odometry       /vo_twist                   /drive
/drive                 /odom                       /inspection
/drive                 /inertial                   /lidar_mask
"""),
    ('navigation', 'nav', '定位与导航', ['nav'],
     '定位时 /map 的发布者换成 /map_server。/inspection 记录规划路径，'
     '底盘则接收速度平滑器的输出。导航目标通过 NavigateToPose 动作发送，图中按话题展示。',
     """
/map_server            /map                        /amcl
/lidar_mask            /scan                       /amcl
/inspection            /initialpose                /amcl
/amcl                  /amcl_pose                  /inspection
/planner_server        /plan                       /inspection
/drive                 /odom                       /controller_server
/controller_server     /cmd_vel_nav                /velocity_smoother
/velocity_smoother     /cmd_vel                    /drive
"""),
    ('docking', 'nav', '视觉对接', ['lock'],
     'A 车首次对接时使用本车相机，平台换向后由 B 车的相机接替。'
     '任务节点向主动头发出舵机指令，机构把卡扣状态同时送给两车。/brace 用于切换连接约束。',
     """
/camera_ros            /wheelleg_camera/image_raw  /inspection
/peer_camera_ros       /peer_camera/image_raw      /inspection
/inspection            /cmd_vel                    /drive
/inspection            /peer/cmd_vel               /peer/peer_balance
/inspection            /servo_targets              /inspection_coupler
/inspection            /brace                      /inspection_coupler
/inspection_coupler    /mechanism                  /inspection
/inspection_coupler    /coupled                    /drive
/inspection_coupler    /coupled                    /peer/peer_balance
"""),
    ('gait', 'nav', '双机步态', ['legs'],
     '两车各有一组测距和姿态反馈。上楼选用 /bow_range、/landing_range，'
     '下楼选用 /aft_range、/stern_range。两路腿部指令始终按车号分发，前后位置互换时话题名不变。',
     """
/bow_ros               /bow_range                  /inspection
/landing_ros           /landing_range              /inspection
/aft_ros               /aft_range                  /inspection
/stern_ros             /stern_range                /inspection
/drive                 /inertial                   /inspection
/peer/peer_balance     /peer/inertial              /inspection
/inspection            /leg_targets                /drive
/inspection            /peer/leg_targets           /peer/peer_balance
""")
]
LABEL = dict(map='建图与栅格反馈', scan='激光预处理', stereo='双目速度估计',
             nav='导航速度传递', lock='对接锁紧信号', legs='双机轮足目标')


def rows(spec):
    return [line.split() for line in spec.strip().splitlines()]


def groups(column, topics):
    result = []
    for i, name in enumerate(column):
        # A repeated topic already forms a fan. Keep that fan separate
        # from a neighbouring one, even if they share a node.
        join = (topics[i] == topics[i-1] or
                (topics.count(topics[i]) == topics.count(topics[i-1]) == 1))
        if result and result[-1][2] == name and join:
            result[-1][1] = i
        else:
            result.append([i, i, name])
    return result


def center(group):
    return 89 + (group[0] + group[1]) * 40


def svg(title, data):
    height = 53 + len(data) * 80
    left, right = [7, 396, 865], [335, 804, 1193]
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1200 {height}" width="1200" height="{height}" role="img">',
           f'<title>{escape(title)} · 由左向右读取</title>',
           '<rect width="100%" height="100%" fill="white"/>',
           '<g text-anchor="middle" font-family="DejaVu Sans,Arial,Noto Sans CJK SC,Microsoft YaHei,sans-serif">',
           '<path d="M8 44 H1192" stroke="#bfced7" stroke-width="2"/>']
    cols = [groups(col, [r[1] for r in data]) for col in zip(*data)]
    for j, lab in enumerate(('发布节点', '话题', '订阅节点')):
        cx = (left[j]+right[j])//2
        col = '#087165' if j == 1 else '#234f73'
        out.append(f'<text x="{cx}" y="31" font-size="25" fill="{col}" font-weight="bold">{lab}</text>')
        for a, b, name in cols[j]:
            cy = center([a, b])
            if j == 1:
                out.append(f'<rect x="{left[j]}" y="{cy-26}" width="408" height="52" fill="#ebf8f5" stroke="{col}" stroke-width="2.4"/>')
            else:
                out.append(f'<ellipse cx="{cx}" cy="{cy}" rx="164" ry="29" fill="#eef5fb" stroke="{col}" stroke-width="2.4"/>')
            fs = (25 if len(name) <= 17 else 23) if j != 1 else (25 if len(name) < 24 else 24)
            out.append(f'<text x="{cx}" y="{cy+8}" font-size="{fs}" fill="#122c40">{escape(name)}</text>')

    def line(x, y, u, v, arrow=False):
        assert x == u or y == v
        end = u-11 if arrow else u
        out.append(f'<path d="M{x} {y} L{end} {v}" fill="none" stroke="#364f62" stroke-width="3" stroke-linecap="square"/>')
        if arrow:
            out.append(f'<path d="M{u} {v} l-14 -7 v14 z" fill="#364f62"/>')

    for i in (0, 1):
        x, u = right[i]+1, left[i+1]-1
        mid = (x+u)//2
        start = 0
        # Every common group boundary closes an independent wiring block.
        for stop in sorted({g[1] for g in cols[i]} & {g[1] for g in cols[i+1]}):
            band = [[center(g) for g in col if start <= g[0] <= stop] for col in cols[i:i+2]]
            a, b = band
            if min(len(a), len(b)) != 1:
                raise ValueError(f'重排 {title} 第 {start + 1} 行，以免出现交叉或虚假连接')
            if a == b:
                line(x, a[0], u, b[0], True)
            else:
                line(mid, min(a+b), mid, max(a+b))
                for y in a:
                    line(x, y, mid, y)
                for y in b:
                    line(mid, y, u, y, True)
            start = stop + 1
    return '\n'.join(out + ['</g>', '</svg>', ''])


def missing(phase, graph):
    """Collect only links required in this phase, including late-created publishers."""
    problems = []
    for key, stage, _, _, _, spec in BOARDS:
        if stage != phase:
            continue
        for sender, topic, receiver in rows(spec):
            t = graph.get(topic, {})
            if sender not in t.get('pub', []) or receiver not in t.get('sub', []) or not t.get('types'):
                problems.append(f'{phase}/{key}  {sender} → {topic} → {receiver}')
    return problems


def audit(graphs):
    problems = [item for phase in ('map', 'nav') for item in missing(phase, graphs[phase])]
    if problems:
        raise ValueError('未观测到下列完整连接，请在节点就绪后重新采集对应阶段\n' + '\n'.join(problems))


def website(graphs):
    links, sections = [], []
    for num, (key, phase, title, shots, note, spec) in enumerate(BOARDS, 1):
        links.append(f'<a href="#{key}">{num:02}　{title}</a>')
        stage = 'SLAM 建图' if phase == 'map' else 'Nav2 与双机协同'
        section = [f'<section id="{key}"><small>0{num}　/　{stage}</small><h2>{title}</h2><p>{note}</p>',
                   f'<a href="{key}.svg"><img src="{key}.svg" alt="{title}发布与订阅关系"></a>']
        section.append('<details><summary>逐行查阅节点、话题及消息类型</summary><div><table><thead><tr>' +
                       ''.join(f'<th>{h}</th>' for h in ('发布节点', '话题', '订阅节点', '消息类型')) + '</tr></thead><tbody>')
        for src, topic, dest in rows(spec):
            typ = ', '.join(graphs[phase][topic]['types'])
            section.append('<tr>'+''.join(f'<td>{escape(cell)}</td>' for cell in (src,topic,dest,typ))+'</tr>')
        section.append('</tbody></table></div></details>')
        for n, shot in enumerate(shots):
            prefix = phase+'/'+shot
            line = (f'<p><strong>rqt_graph　{LABEL[shot]}</strong>　'
                    f'<a href="{prefix}.png">查看原图</a> / <a href="{prefix}.dot" download>DOT</a>'
                    f' / <a href="{phase}/graph.json" download>采集数据</a></p>'
                    f'<img src="{prefix}.png" alt="rqt_graph {LABEL[shot]} 原生画面">')
            section.append(line if not n else '<details><summary>另看激光预处理</summary>'+line+'</details>')
        section.append(f'<footer>实时查看　<code>bash show_graph.sh --live {shots[0]}</code>　<a href="#top">回到页首 ↑</a></footer></section>')
        sections.append('\n'.join(section))
    return '''<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>轮腿机器人 · ROS 2 节点与话题</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#edf3f5;color:#153348;font:17px/1.75 "Noto Sans CJK SC","Microsoft YaHei",sans-serif}
main{margin:auto;max-width:1140px;padding:26px 3% 60px}section,header{background:white;padding:3% 4%;border:1px solid #d7e3e9;border-radius:14px}
h1,h2{margin:4px 0;font-weight:700;line-height:1.35}h1{font-size:clamp(23px,4vw,36px)}h2{font-size:26px}p{margin:12px 0 18px}
nav{display:flex;gap:9px;flex-wrap:wrap;margin:17px 0}nav a{background:#183f5b;color:white;border-radius:6px;padding:6px 15px;text-decoration:none;font-size:15px}
a,small{color:#006e66}small{font-weight:700;letter-spacing:1px}nav a:hover{background:#006e66}
section{margin-bottom:22px;scroll-margin:12px}img{display:block;width:100%;height:auto;margin:8px auto 20px}
details,footer{background:#f1f6f8;padding:12px 16px;border-radius:6px;margin:16px 0}footer{font-size:15px;margin-bottom:0}
summary{cursor:pointer;color:#234f73}details div{overflow:auto}table{font:14px/1.8 monospace;white-space:nowrap;border-collapse:collapse}
td,th{padding:5px 8px;text-align:left;border-bottom:1px solid #cfdee4}code{overflow-wrap:anywhere;color:#003d49}
@media print{body{background:white}nav,details,footer,header{display:none}section{break-after:page;border:none}section:last-child{break-after:auto}}
</style></head><body><main id="top"><header><small>ROS 2 HUMBLE　 /　室外港区仿真</small>
<h1>轮腿机器人的节点与话题</h1><p>沿箭头从左往右读。蓝色椭圆是节点，绿色方框是话题。同名节点在不同位置代表同一个节点。每组上图依照采集记录重新排线，下图是筛选话题后的原生画面。点击上图可放大查看。</p>
本页离线可用。进入工作空间后，运行 <code>bash show_graph.sh --demo --rough</code> 可同时启动港区仿真和实时计算图。</header>
<nav>''' + ''.join(links) + '</nav>\n' + '\n'.join(sections) + '\n</main></body></html>\n'


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('folder', type=Path)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    folder = args.folder
    graphs = {p: json.loads((folder/p/'graph.json').read_text(encoding='utf-8')) for p in ['map', 'nav']}
    audit(graphs)
    generated = {key+'.svg': svg(title, rows(spec)) for key, _, title, _, _, spec in BOARDS}
    generated['index.html'] = website(graphs)
    files = [p+'/graph.json' for p in graphs]
    for _, phase, _, shots, _, _ in BOARDS:
        for shot in shots:
            for suffix in ('.dot', '.png'):
                name = phase+'/'+shot+suffix
                content = (folder/name).read_bytes()
                if not content.startswith(b'\x89PNG' if suffix == '.png' else b'digraph'):
                    raise ValueError('文件无效 '+name)
                files.append(name)
    for name, txt in generated.items():
        path = folder/name
        if args.check:
            if txt != path.read_text(encoding='utf-8'):
                raise ValueError(f'请更新 {path}')
        else:
            path.write_text(txt, encoding='utf-8')
    manifest = ''.join(hashlib.sha256((folder/f).read_bytes()).hexdigest()+'  '+f+'\n' for f in sorted(files+list(generated)))
    if args.check:
        if (folder/'sha256.txt').read_text() != manifest:
            raise ValueError('采集文件或图件已改变，请核查后重新生成。')
    else:
        (folder/'sha256.txt').write_text(manifest, encoding='utf-8')
    print(f'已核对 {len(BOARDS)} 组图中的 {sum(len(rows(b[-1])) for b in BOARDS)} 条发布－话题－订阅关系。')
    print(folder/'index.html')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError) as err:
        sys.exit(str(err))

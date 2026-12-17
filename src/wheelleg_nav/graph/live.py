"""ROS 2 Humble. Embed the installed rqt_graph plugin with selectable topic filters."""
import argparse
import json
from pathlib import Path
import signal
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from python_qt_binding.QtCore import QObject, QTimer
from python_qt_binding.QtGui import QIcon
from python_qt_binding.QtWidgets import QApplication, QComboBox, QLabel, QVBoxLayout, QWidget
from rqt_graph.ros_graph import RosGraph

# The two filters are exact ROS names separated by commas, not aliases.
VIEWS = {
    'auto': ('自动切换建图和导航', '', ''),
    'scan': ('激光预处理', '/lidar_ros,/lidar_mask,/inspection', '/scan_raw,/scan'),
    'map': ('激光建图', '/lidar_ros,/lidar_mask,/slam_toolbox,/inspection',
            '/scan_raw,/scan,/map'),
    'nav': ('导航调速', '/controller_server,/velocity_smoother,/drive',
            '/cmd_vel_nav,/cmd_vel'),
    'stereo': ('双目里程计', '/camera_ros,/right_camera_ros,/stereo_odometry,/drive',
               '/wheelleg_camera/image_raw,/right_camera/image_raw,/vo_twist'),
    'legs': ('双机腿长', '/inspection,/drive,/peer/peer_balance',
             '/leg_targets,/peer/leg_targets'),
    'lock': ('对接锁紧', '/inspection,/inspection_coupler,/drive,/peer/peer_balance',
             '/servo_targets,/coupled'),
    'all': ('全部话题', '/', '/')
}


class Context(QObject):
    def __init__(self, node):
        super().__init__()
        self.node = node

    def serial_number(self):
        return 1

    def add_widget(self, widget):
        self.widget = widget


def extract(graph, node):
    """Return only discovered endpoints. Keep in/out separate even for feedback loops."""
    info = dict(node.get_topic_names_and_types())
    endpoints = {}
    for edge in graph.nt_all_edges:
        start, end = edge.start, edge.end
        if start.startswith(' '):
            topic, name, side = start.strip(), end, 'sub'
        else:
            topic, name, side = end.strip(), start, 'pub'
        if name == node.get_fully_qualified_name():
            continue
        row = endpoints.setdefault(topic, {'types': sorted(info.get(topic, [])),
                                           'pub': [], 'sub': []})
        if name not in row[side]:
            row[side].append(name)
            row[side].sort()
    return dict(sorted(endpoints.items()))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--capture', type=Path, help='Save a live observation then exit')
    parser.add_argument('--view', choices=VIEWS, default='auto')
    parser.add_argument('--timeout', type=float, default=120)
    args = parser.parse_args()
    app = QApplication(['wheelleg_graph'])
    if not QIcon.hasThemeIcon('view-refresh'):
        QIcon.setThemeName('Humanity')
    # Let Qt finish an in-progress refresh before ROS shuts down.
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    quitting = False
    def close(*_):
        nonlocal quitting
        quitting = True
        app.quit()
    if not args.capture:
        signal.signal(signal.SIGINT, close)
        signal.signal(signal.SIGTERM, close)
    node = rclpy.create_node('wheelleg_graph_reader')
    context = Context(node)
    graph = RosGraph(context)
    w = context.widget
    w.graph_type_combo_box.setCurrentIndex(2)
    w.namespace_cluster_spin_box.setValue(0)
    for option in ('actionlib','dead_sinks','leaf_topics','group_image','group_tf',
                   'hide_tf_nodes','hide_dynamic_reconfigure','quiet','unreachable'):
        getattr(w, option + '_check_box').setChecked(False)
    w.auto_fit_graph_check_box.setChecked(True)
    graph.initialized = True

    def automatic():
        nodes = graph._graph.nn_nodes
        if '/controller_server' in nodes:
            return 'nav'
        if '/peer/peer_balance' in nodes:
            return 'lock'
        return 'map'

    active = None
    def select(key):
        nonlocal active
        if key == 'auto':
            key = automatic()
        active = key
        if not args.capture:
            print("rqt_graph 视图", VIEWS[key][0], flush=True)
        _, nodes, topics = VIEWS[key]
        w.filter_line_edit.setText(nodes)
        w.topic_filter_line_edit.setText(topics)
        w.filter_line_edit.setCursorPosition(0)
        w.topic_filter_line_edit.setCursorPosition(0)
        graph._refresh_rosgraph()
        app.processEvents()
        graph._fit_in_view()

    def save(path):
        from diagrams import missing
        waiting = None
        path.mkdir(parents=True, exist_ok=True)
        until = time.monotonic() + args.timeout
        time.sleep(3.0)
        while True:
            # Snapshot raw graph before the RQT display filters are applied.
            graph.initialized = False
            graph._update_rosgraph()
            graph.initialized = True
            topics = extract(graph._graph, node)
            have = set(graph._graph.nn_nodes)
            if '/slam_toolbox' in have and '/controller_server' not in have:
                phase = 'map'
            elif '/controller_server' in have and '/slam_toolbox' not in have:
                phase = 'nav'
            else:
                phase = None
            # The mission advertises /initialpose only after cameras and both
            # vehicles are ready. Check the same links as the offline renderer.
            todo = missing(phase, topics) if phase else ['未检测到单一实验阶段']
            if not todo:
                break
            if todo[0] != waiting:
                waiting = todo[0]
                print('等待连接', waiting, flush=True)
            if time.monotonic() > until:
                raise RuntimeError('请核对港区实验阶段和 ROS_DOMAIN_ID。仍缺少\n' + '\n'.join(todo))
            time.sleep(0.5)
        out = path / phase
        out.mkdir(exist_ok=True)
        (out/'graph.json').write_text(json.dumps(topics, indent=2, ensure_ascii=False)+'\n')
        print('采集到', phase, len(topics), '个话题，目录', out, flush=True)
        w.filter_line_edit.setMinimumWidth(440)
        w.topic_filter_line_edit.setMinimumWidth(480)
        w.resize(1600, 400)
        w.show()
        app.processEvents()
        for key in (['map','scan','stereo'] if phase == 'map' else ['nav','legs','lock']):
            select(key)
            app.processEvents()
            if not w.grab().save(str(out / (key+'.png'))):
                raise OSError('保存 Qt 画面失败')
            (out / (key+'.dot')).write_text(graph._current_dotcode)

    try:
        if args.capture:
            save(args.capture)
            return
        box = QWidget()
        box.setWindowTitle('轮腿机器人  ·  rqt_graph  /  ROS 2 Humble')
        layout = QVBoxLayout(box)
        pick = QComboBox()
        for key, (label, _, _) in VIEWS.items():
            pick.addItem(label, key)
        pick.setCurrentIndex(list(VIEWS).index(args.view))
        layout.addWidget(pick)
        layout.addWidget(w, 1)
        status = QLabel()
        layout.addWidget(status)
        box.resize(1240, 650)
        box.show()

        previous = None
        def refresh():
            nonlocal previous
            if quitting:
                return
            graph._update_rosgraph()
            if pick.currentData() == 'auto' and automatic() != active:
                select('auto')
            present = graph._graph.nn_nodes
            label = ('SLAM 建图' if '/slam_toolbox' in present else
                     'Nav2 导航与对接' if '/controller_server' in present else
                     '近距对接' if '/peer/peer_balance' in present else '等待仿真')
            if label != previous:
                previous = label
                print('rqt_graph 阶段', label, flush=True)
            status.setText(label + '    每 3 秒刷新一次。上方选取链路，亦可编辑原生过滤框。')

        pick.currentIndexChanged.connect(lambda i: select(pick.itemData(i)))
        select(args.view)
        refresh()
        timer = QTimer(box)
        timer.timeout.connect(refresh)
        timer.start(3000)
        if not quitting:
            app.exec_()
        timer.stop()
    finally:
        graph.shutdown_plugin()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

# 查看轮腿机器人的 ROS 2 计算图

从项目根目录运行。只想看图时，解压或克隆后执行一行即可。

~~~bash
bash show_graph.sh
~~~

浏览器打开[离线图册](example/index.html)。没有图形桌面时脚本会打印入口路径。网页只使用本地文件，保持整个 graph 目录的相对位置即可。在 GitHub 网页上也可以直接点开下列 SVG。

| 图 | 读图时可以跟踪的信号 | 实时过滤参数 |
|---|---|---|
| [激光建图](example/mapping.svg) | 看同一帧 /scan 如何分送给建图和巡测程序 | map、scan |
| [双目与里程计](example/stereo.svg) | 从左右相机追到 /vo_twist 和 /odom | stereo |
| [定位与导航](example/navigation.svg) | 区分规划路径 /plan、平滑前速度 /cmd_vel_nav 和底盘指令 /cmd_vel | nav |
| [视觉对接](example/docking.svg) | 比较发给机构的 /servo_targets 和发给两车的 /coupled | lock |
| [双机步态](example/gait.svg) | 平台换向时比较 /leg_targets 和 /peer/leg_targets | legs |

椭圆表示节点，方框表示话题。每行从发布者读到订阅者。同名节点分行重复出现，例如 /inspection 接收 /scan，又在下一行发出 /cmd_vel。话题连接显示 ROS 接口的注册关系。要查看某个时刻的实际消息，运行 ros2 topic echo。图中选取主要话题，动作和服务可另用 ros2 action list 和 ros2 service list 查看。

## 同时启动仿真和实时图

在 Ubuntu 22.04 图形桌面上安装项目的仿真依赖，另需 ROS 2 Humble 的 ros-humble-rqt-graph 和 graphviz。实时分组窗口使用 Humble 随附的 rqt_graph 插件和系统 Python 3。其他 ROS 发行版的插件接口可能不同。

~~~bash
bash show_graph.sh --demo --rough
~~~

脚本调用项目自带的 run_lab.sh 完成编译和港区仿真，显示实时计算图。省略 --rough 则运行装备舱。编译时可能暂时显示“等待仿真”。激光建图时显示扫描和地图，切入 Nav2 后显示速度控制。两次启动 Gazebo 之间有短暂空档。图窗口每 3 秒刷新，可在窗口上方切换过滤组。终端按 Ctrl+C 结束本次演示。

## 仿真已经运行时

以下命令各自独立，在另一个终端进入项目根目录后任选一条。单独启动查看器不会发送运动指令。

~~~bash
bash show_graph.sh --live           # 自动跟随实验阶段
bash show_graph.sh --live stereo    # 只看双目里程计
bash show_graph.sh --live lock      # 只看机构和锁紧状态
bash show_graph.sh --live legs      # 只看双机腿部目标
bash show_graph.sh --live all       # 展开节点和话题，便于自行筛选
bash show_graph.sh --rqt            # 原生 rqt_graph 窗口
~~~

需要同时观察 Gazebo 和 RViz2 时，先运行 bash run_lab.sh --rough --gui --rviz，再在另一个终端执行 bash show_graph.sh --live。两边要用同一实验域。run_lab.sh 默认用 61，仅在本机发现节点。查看器优先读取 LAB_DOMAIN，其次读取 ROS_DOMAIN_ID，均未设置时使用 61。若图为空，确认仿真阶段和实验域。例如首次启动用 LAB_DOMAIN=75 bash run_lab.sh --rough，则另一个终端用 LAB_DOMAIN=75 bash show_graph.sh --live。

## 用自己的实验记录重画

一次采集只对应当前阶段。程序会等到该阶段的各条连接就绪再写文件，最长等待 120 秒。用港区模式从头运行，在另一个终端进入根目录。第一次等 A 车开始巡测，第二次等 Nav2 激活、B 车出现。两次都写入同一个新目录，脚本分别放入 map 和 nav 子目录。重复采集同一阶段会覆盖该阶段文件。

~~~bash
out="runs/graph-$(date +%Y%m%d-%H%M%S)"
bash show_graph.sh --capture "$out"       # A 车建图时
# 等待切入导航阶段，再执行以下两行
bash show_graph.sh --capture "$out"       # Nav2 已激活时
bash show_graph.sh --render "$out"
~~~

打开新目录中的 index.html。map 与 nav 各包含 graph.json、原生 DOT 和 Qt 窗口截图。live.py 从 rqt_graph 的节点与话题连接读取发布端和订阅端，记录消息类型。diagrams.py 按实验功能筛选连接，排成左右三列。发布者、话题或订阅者缺失时脚本会列出缺项并停止生成。

运行 bash show_graph.sh --check 可离线核对仓库示例的 37 条关系、5 张 SVG、离线网页和采集文件的校验值。原生图保留 rqt_graph 自动布局，分图采用水平或竖直的连接线。离线重画与校验只需 Python 3 标准库。

执行 python3 src/wheelleg_nav/test/test_graph.py 可在没有 ROS 的电脑上测试五项内容，包括初始位姿延迟出现、锁紧信号缺少一个接收端、两个阶段独立采集、复现 SVG 和检查正交连线有无交叉。

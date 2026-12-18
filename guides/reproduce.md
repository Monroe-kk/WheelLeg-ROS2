# 从源码复现实验

以下命令均从项目根目录执行。仓库本身就是工作空间，保留 `src/` 下的相对位置。建议在 Ubuntu 22.04 上使用原生 ROS 2 Humble 和系统 Python。Gazebo Classic 11 通过 gazebo_ros 加载插件。

## 环境与编译

如果从 GitHub 的 Download ZIP 下载，先完整解压。脚本均可通过 Bash 启动，不依赖可执行位。图形桌面下打开新终端，确认未叠加其他机器人工作空间。项目可以放在中文目录，路径中请避开空格。安装脚本会为 ZIP 解压时丢失执行权限的 ROS 入口脚本补上执行权限。

~~~bash
bash install.sh --check
bash install.sh
~~~

第一条只检查环境，缺包时退出码非零。第二条先确认 ROS 基础环境，列出缺包后调用系统 apt 安装，并用 colcon 编译。已有依赖时跳过 apt。可按需添加 `--yes` 跳过 apt 确认，`--no-build` 只装依赖，`--render` 加装 VTK 与 FFmpeg。可用下面的命令单独复查编译和测试。

~~~bash
source /opt/ros/humble/setup.bash
colcon list
colcon build --symlink-install --packages-up-to wheelleg_nav
source install/setup.bash
python3 -m unittest discover -s src/wheelleg_nav/test
bash show_graph.sh --check
~~~

`colcon list` 将列出 wheelleg_1、wheelleg_nav。ctrl_blc_2 在这里仅提供反馈增益文件。每次运行 run_lab.sh 会自动编译和加载这两个包。源代码和图的测试不需要启动 Gazebo。

## 分阶段操作

建议先任选一个场景跑一遍，等该进程退出再开始下一次。同一实验域只运行一套仿真。端口冲突时，在每个终端运行 `export LAB_DOMAIN=75`。默认实验域为 61。

~~~bash
# 装备舱与港区从头运行，按顺序自动切换
bash run_lab.sh --both --gui --rviz
# 仅跑港区建图
bash run_lab.sh --rough --map-only
# 直接加载随附的港区或装备舱地图
bash run_lab.sh --rough --map-from maps/port --gui --rviz
bash run_lab.sh --map-from maps/deck --gui --rviz
~~~

要复用自己的地图，把 `maps/port` 换成上一次港区建图的完整结果目录。目录需含 deck.yaml、deck.pgm、map.csv、map.json 和 start.png。导航和报告还会复用 map/ 与 frames/ 中的记录。两种场景的文件名相同，请按场景匹配。

建图阶段只有 A 车。日志从 survey0 走到 survey6 后保存地图，Gazebo 重启，B 车才加入。导航阶段等待 Nav2 的九个生命周期节点激活，A 车先到巡检点，再到会合点。进入视觉伺服后，检查侧视画面和机构日志。上楼时两车锁紧，B 车在前。平台换向后，B 车识别 A 车的标记并重新对接。

## 在另一个终端检查

~~~bash
bash show_graph.sh --live
~~~

关闭上面的窗口后，或另开终端查询。下面命令以默认实验域为例。

~~~bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=61
ros2 topic echo /clock --once
ros2 topic info /scan
ros2 run tf2_ros tf2_echo map base_footprint
# Ctrl+C 结束 tf2_echo，再于导航阶段执行
ros2 lifecycle get /amcl
ros2 action info /navigate_to_pose
ros2 topic info /coupled
~~~

## 对照和结果

- `bash demo.sh 5 --mode fusion --view gz` 从近场起步。切换 fixed 或 visual 可选固定头或视觉伺服。单次记录在 trial_metrics.json。
- `bash demo.sh 6` 每组 4 个工况，共 12 次。固定头有未锁住的工况，表格保留全部尝试。若样本不可用，先看对应的日志和 failure.json。
- `bash demo.sh 7 --probe all --view batch` 先做单机轮式、合体轮式，再载入港区地图做完整往返。在 runs/stairs-时间戳/rigid/ 查看 controls.png 和 stair_controls.json。底层命令 `bash run_lab.sh --probe rigid` 只跑一个步态周期，适合调试。
- 双场景查看 runs/pair-时间戳/轮腿仿真入口.html。deck 为装备舱，reef 为港区。查看各自的 metrics.json → checks 可定位未通过的项目。网页上的目标落点与实测结果分别来自指令和关节反馈。

## 检查下楼时的支撑

打开港区结果目录下的 `return_steps.csv`，按 `cycle` 和 `foot` 找到每次摆腿。`gap_mm` 记录摆动轮落地后的间隙，`support_gap_mm` 记录它抬起时其余三轮离接触面的最大距离。两项验收线均为 2 mm。即使机器人到达楼梯底部，也要检查中途有没有支撑轮离地。

两台车分别发布编码器换算的轮心坐标。步态控制每次最多前进一个 10 ms 节拍。当任一侧的反馈比机构时钟晚 55 ms 以上，或任一条腿与上一条指令相差超过 19 mm，两车保持当前目标，等反馈追上再继续。平台调头后程序会交换前后车的反馈顺序。持续收不到有效反馈会触发超时，日志保存在本次实验目录。

## 常见问题

| 现象 | 处理方法 |
|---|---|
| 初次启动长时间显示编译中 | Gazebo C++ 插件首次编译较慢。内存不足可用 `CMAKE_BUILD_PARALLEL_LEVEL=1 bash install.sh`。 |
| 找不到 ROS、Gazebo 或开发包 | 核对 Ubuntu 22.04、Humble Desktop 及软件源。执行 `bash install.sh --check` 列出缺少的依赖。 |
| 找不到 aruco 或 cv_bridge | 退出 Conda，使用 /usr/bin/python3。检查用户目录安装的 OpenCV 是否覆盖 Ubuntu 包。 |
| 相机没有帧、Gazebo 黑屏 | 在有 X11 或 XWayland 的桌面启动。可试 `LIBGL_ALWAYS_SOFTWARE=1 bash demo.sh 2 --view batch`。后台模式仍需 OpenGL 上下文。 |
| 实时图暂时为空 | 检查两个终端 LAB_DOMAIN 一致，确认当前处于对应阶段。建图与导航间会重新启动 Gazebo。 |
| 想单独查看完整记录 | 保留 docs 下的目录关系，打开 docs/index.html。直接打开 GitHub 的 HTML 文件页只会显示源码。 |
| 运行结果和示例有差别 | 先对照 map_launch.log、activation.log、nav_launch.log 和 checks。相机调度及接触求解会影响结果，重跑时保留原始目录以便比较。 |

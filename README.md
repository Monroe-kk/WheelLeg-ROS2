# WheelLeg-ROS2　双机自主对接与轮足协同越障

**[▶ 在线交互演示](https://monroe-kk.github.io/WheelLeg-ROS2/)**　·　[English](README_EN.md)　·　[快速开始](#快速开始)　·　[港区演示视频](docs/port/mission.mp4)　·　[实验数据](examples/)　·　[节点与话题](src/wheelleg_nav/graph/README.md)

**两台机器人分别靠两只轮子平衡，锁紧后能一起跨过七级台阶。** A 车先在装备舱或港区建图，绕过障碍接近 B 车。它用前置相机找到 B 车尾部的标记，调整腿长和主动头姿态，直到三只滑爪扣住。上楼由 B 车领队。到达平台后，两车解锁、调头、重新对接，由 A 车领队下楼。

![黄色 A 车与青色 B 车在港区合体上楼，按仿真位姿重建](docs/port/stride_ray.png)

哈尔滨工程大学 · 未来技术学院 · 康纭瑞　｜　国家级大学生创新训练项目衍生仿真

`Ubuntu 22.04`　`ROS 2 Humble`　`Gazebo Classic 11`　`Nav2`　`OpenCV`　`C++ / Python`

## 看一遍完整任务

**无需安装 ROS。** 下载仓库并解压后，用浏览器打开 [docs/index.html](docs/index.html)，或在项目根目录执行 `bash demo.sh 9`。回放中心有 9 个视频跳转点。打开平地或上下楼回放可拖动时间轴、查看轮心轨迹和支撑区域。GitHub 的文件浏览页显示 HTML 源码，请使用网页演示或本地文件。

| 01　变腿长 LQR · 抬升再回落 | 02　SLAM · 七点巡测 |
|:---:|:---:|
| ![腿长与俯仰角](docs/gifs/balance.gif) | ![激光地图与前视图](docs/gifs/mapping.gif) |
| **03　Nav2 · 从集装箱间绕行** | **04　ArUco · 主动头插入并锁紧** |
| ![导航路径与前视图](docs/gifs/navigation.gif) | ![首次首尾对接](docs/gifs/dock.gif) |
| **05　对角小跑 · 两腿同时抬起** | **06　四拍慢步 · 逐足下楼** |
| ![对角轮足上楼](docs/gifs/climb.gif) | ![三足支撑下楼](docs/gifs/descend.gif) |

<details><summary><strong>看平台换向 · 为什么下楼换了领队？</strong></summary>

![平台分离与重新定向](docs/gifs/turn.gif)

B 车让出原地转身的空间，两车各自旋转约 180°。第二次靠近改用 B 车相机观察 A 车尾部的标记。前后位置交换，轮腿指令仍按车号发送。

</details>

建图与导航画面将采样轨迹叠加到最终栅格地图，右侧为 Gazebo 前视相机。其余片段按 Gazebo 记录的车身姿态、关节角与机构行程重建。视频标出了各段的播放倍速。

## 快速开始

需要 **Ubuntu 22.04、[ROS 2 Humble Desktop](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)** 和能显示 OpenGL 图形的 X11 或 XWayland 桌面。在没有加载其他机器人工作空间的 Bash 终端执行以下命令。若已下载 ZIP，请先解压到路径不含空格的目录，在项目根目录从第三行开始。

~~~bash
git clone --depth 1 https://github.com/Monroe-kk/WheelLeg-ROS2.git
cd WheelLeg-ROS2
bash install.sh
bash demo.sh
~~~

安装脚本检查已装的包，只在缺少依赖时调用 apt，随后编译并执行测试。不会改写 `.bashrc`。运行 `bash install.sh --check` 仅做环境检查。首次编译两个 Gazebo 插件需要一些时间。

**第一次推荐选 3 → 2 → 2**，载入港区地图，在 Gazebo 和 RViz2 中观察巡检、对接和上下楼。要完整复现实验，选 **1 → 1 → 1**。第一台车完成建图后，程序会关闭当前仿真，保存地图并重启双机场景。等终端出现 `启动 nav`，地图服务器和 AMCL 就开始工作。

| 菜单 | 内容 | 命令行等价示例 |
|---|---|---|
| 1 | 两个场景，重新建图并导航 | `bash demo.sh 1 --view full` |
| 2 | 装备舱巡检与平地步态 | `bash demo.sh 2 --view gui` |
| 3 | 港区七级台阶往返，跳过巡测 | `bash demo.sh 3 --saved --view gui` |
| 4 | 只建图，保存 PGM 与 YAML | `bash demo.sh 4 --scene port --view gui` |
| 5 | 在会合点直接测试视觉对接 | `bash demo.sh 5 --mode fusion --view gz` |
| 6 | 三种控制方法、四种初始偏差 | `bash demo.sh 6` |
| 7 | 比较单机、合体轮行和合体迈步 | `bash demo.sh 7 --probe all --view batch` |
| 8 | 浏览五组节点与话题 | `bash demo.sh 8` |
| 9 | 随附演示 / 本地最新完整回放 | `bash demo.sh 9` / `bash demo.sh 9 --latest` |

`full` 打开 Gazebo、RViz2 和实时 rqt_graph，`gui` 打开前两个窗口，`gz` 只开 Gazebo，`batch` 不开观察窗口。近场独立试验不启动 Nav2 和 RViz2。相机在后台模式仍需图形环境。`Ctrl+C` 停止当前实验。用 `--dry-run` 可预览所选命令。

## 在哪里看结果

每次运行均写入新的 `runs/` 子目录。完整双场景运行结束后，在终端给出的路径打开 `轮腿仿真入口.html`。单场景打开 `index.html`，数据见 `metrics.json`。独立建图输出 `deck.pgm` 和 `deck.yaml`。对接对比保存 `results.csv`，越障三组对比汇总在 `rigid/controls.png`。

| 装备舱 · 泵组与设备通道 | 港区 · 错位货箱与阶梯 |
|:---:|:---:|
| ![装备舱](docs/deck/room.png) | ![港区](docs/port/harbor.png) |
| ![舱内建图与自主巡检](docs/deck/routes.png) | ![港区建图与自主巡检](docs/port/routes.png) |

以下数值来自随附的两组仿真记录。会合点误差比较 Nav2 目标与停车时的车体位置，锁紧偏差比较插头与卡座轴线，两个数对应不同阶段。

| 场景 | Nav2 行驶距离 | 会合点位置误差 | 首次锁紧径向偏差 | 自动检查 |
|---|---:|---:|---:|---:|
| [装备舱](docs/deck/metrics.json) | 6.074 m | 9.47 cm | 0.981 mm | 13/13 |
| [港区](docs/port/metrics.json) | 7.761 m | 13.24 cm | 0.379 mm | 19/19 |

**同一组 50 mm 高的台阶。** 单机双轮和合体纯轮式都停在第一级前。合体切换到步态后，用 42 次对角抬腿登上 350 mm 高的平台。换向后用 84 次单足摆动下楼。各组起步位置、速度和停车条件见 [越障记录](examples/stair_controls.json)。

![三种方式下前轮轮心与第一级边缘的位置](docs/port/controls.png)

<details><summary>固定头、视觉伺服与融合伺服的 12 次对照</summary>

在同样四组横向偏差、航向角和高度差下，固定头成功锁紧两次，视觉和融合伺服各四次。横向初始偏差为 40 mm 时，融合伺服锁紧偏差为 0.885 mm，视觉伺服为 1.069 mm。横向偏差为 −50 mm 时，视觉伺服的偏差更小。详见[逐次记录](examples/comparison.csv)。

![三种对接方法的锁紧结果](docs/images/comparison.png)
</details>

<details><summary>自平衡、接触与上下楼曲线</summary>

![俯仰角与腿长](docs/port/balance.png)
![弹簧卡扣接触](docs/port/contact.png)
![上楼轨迹](docs/port/gait.png)
![下楼轨迹](docs/port/descent.png)

[上楼逐步记录](examples/footsteps.csv) · [下楼逐步记录](examples/return_steps.csv)
</details>

## 顺着 ROS 话题读代码

![导航速度、路径记录与定位话题](src/wheelleg_nav/graph/example/navigation.svg)

蓝色椭圆是节点，绿色矩形是话题。仿真运行时另开终端，在项目根目录执行 `bash show_graph.sh --live`。只看原生界面可用 `bash show_graph.sh --rqt`。离线图册按建图、双目、定位、对接和步态分组，整理了 37 条连接。

| 模块 | 入口 | 做了什么 |
|---|---|---|
| 模型与场景 | [scene.py](src/wheelleg_nav/scripts/scene.py) · [terrain.py](src/wheelleg_nav/scripts/terrain.py) | 构造四连杆轮腿、装备舱、货箱和七级台阶 |
| 底层平衡 | [balance.cpp](src/wheelleg_nav/balance.cpp) · [增益表](src/ctrl_blc_2/ctrl_blc_2/coefficient.txt) | 融合惯性和轮速反馈，随腿长调整 LQR 增益 |
| 里程计与定位 | [stereo.py](src/wheelleg_nav/scripts/stereo.py) · [启动文件](src/wheelleg_nav/launch/lab.launch.py) | 双目速度修正、SLAM Toolbox、地图保存、AMCL |
| 路径与跟踪 | [任务节点](src/wheelleg_nav/scripts/mission.py) · [Nav2 参数](src/wheelleg_nav/config/nav2.yaml) | NavFn A* 与调节型纯追踪控制 |
| 首尾对接 | [coupler.py](src/wheelleg_nav/scripts/coupler.py) · [latch.cpp](src/wheelleg_nav/latch.cpp) | 90 mm ArUco、PnP、3-RRR 球面机构和弹簧滑爪 |
| 合体迈步 | [gait.py](src/wheelleg_nav/scripts/gait.py) | 上楼对角小跑，下楼四拍慢步，轮足切换与端墙测距 |
| 检查结果 | [review.py](src/wheelleg_nav/scripts/review.py) · [测试](src/wheelleg_nav/test/) | 从轨迹、轮心位置和机构日志复核运动 |

[控制与模型细节](src/wheelleg_nav/README.md) · [计算图与采集步骤](src/wheelleg_nav/graph/README.md) · [逐步复现与排错](guides/reproduce.md)

## 作者与致谢

康纭瑞，哈尔滨工程大学未来技术学院，智慧海洋技术（本博贯通）。项目源于国家级大学生创新训练项目“基于视觉引导的轮腿机器人自主对接控制与实验验证”。

感谢团队前期完成的 `wheelleg_1` 装配和 `ctrl_blc_2` 变腿长控制工作。轮腿运动学参考 Chen、Cao、Wu 和 Xing 的 *A Wheel-legged Robot Capable of Autonomous Docking*（ICMA 2025），并参考吴华烨关于自重构轮腿机器人的研究。当前开源版本提供 Gazebo 仿真模型、增益表、控制源码及示例记录。

[Apache-2.0](LICENSE) · [来源与改动](NOTICE)

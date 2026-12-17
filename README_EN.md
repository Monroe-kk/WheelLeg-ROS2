# WheelLeg-ROS2 · Two balancing robots, one four-legged climber

**[▶ Interactive demo](https://monroe-kk.github.io/WheelLeg-ROS2/)** · [中文](README.md) · [72-second film](docs/port/mission.mp4) · [Interactive replay files](docs/) · [Example measurements](examples/)

Robot A surveys the pier, passes two staggered rows of containers and approaches robot B. It uses a 90 mm ArUco marker to align a spherical 3-RRR coupler with a spring latch. B leads the climb. On the landing they separate, turn and dock again. A leads the descent.

![Two robots climbing the stairs, reconstructed from joint and body logs](docs/port/stride_ray.png)

| Variable-length LQR | Seven-waypoint survey |
|:---:|:---:|
| ![Leg motion](docs/gifs/balance.gif) | ![SLAM](docs/gifs/mapping.gif) |
| **Nav2 path tracking** | **A docks with B** |
| ![Nav2](docs/gifs/navigation.gif) | ![Dock](docs/gifs/dock.gif) |
| **Diagonal trot uphill** | **One foot at a time downhill** |
| ![Ascent](docs/gifs/climb.gif) | ![Descent](docs/gifs/descend.gif) |

The first-person views use Gazebo frames next to recorded paths over the final grid. External views reconstruct body and joint poses from simulation logs. [Watch the turn on the landing](docs/gifs/turn.gif).

## First run

For an offline tour, download and extract the repository, then open [docs/index.html](docs/index.html) in a browser. Keep the folders together. No ROS installation is needed for replay.

For simulation use Ubuntu 22.04, [ROS 2 Humble Desktop](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html), Gazebo Classic 11 and a working graphical session with OpenGL. Even batch runs render camera images. Use a path without spaces. Open a clean Bash terminal in the project root.

~~~bash
# Skip the first two lines if already in the extracted ZIP folder
git clone --depth 1 https://github.com/Monroe-kk/WheelLeg-ROS2.git
cd WheelLeg-ROS2
bash install.sh               # installs missing dependencies, builds, runs tests
bash demo.sh                  # interactive menu, in Chinese
~~~

Choose 3 → 2 → 2 to load the saved port map and launch Gazebo and RViz2. For the two full missions choose 1 → 1 → 1. The simulator restarts after mapping to add robot B. Press Ctrl+C in the launch terminal to stop.

| Experiment | Command from project root |
|---|---|
| Survey and run both environments with live rqt_graph | `bash demo.sh 1 --view full` |
| Equipment room with Gazebo and RViz2 | `bash demo.sh 2 --view gui` |
| Port with saved map, Gazebo only | `bash demo.sh 3 --saved --view gz` |
| Map the pier without opening viewers | `bash demo.sh 4 --scene port --view batch` |
| Short docking trial | `bash demo.sh 5 --mode fusion --view gz` |
| Twelve paired trials across three controllers | `bash demo.sh 6` |
| Solo wheels, coupled wheels, then a full stair run | `bash demo.sh 7 --probe all --view batch` |
| Open offline ROS graphs / attach a live viewer | `bash demo.sh 8` / `bash demo.sh 8 --graph live` |
| Bundled / most recent replay | `bash demo.sh 9` / `bash demo.sh 9 --latest` |

Preview a command with `--dry-run`. To avoid a port conflict prefix the launch command and all viewers with the same `LAB_DOMAIN=75`. The default is 61. Run `bash show_graph.sh --check` to verify all 37 selected publisher–topic–subscriber relationships. [Graph guide](src/wheelleg_nav/graph/README.md) · [Navigation links](docs/graph/navigation.svg).

## Reproduce the measurements

Results go to a new subdirectory of `runs/`. Open `index.html` for the per-scene replay and `metrics.json` to inspect individual checks. A paired run also prints the location of its summary page. In standalone trials consult `trial_metrics.json` or `single.json`. The comparison command writes `results.csv`, including missed latches.

| Included run | Nav2 distance | Rendezvous error | First latch radial offset | Checks |
|---|---:|---:|---:|---:|
| [Indoor](docs/deck/metrics.json) | 6.074 m | 9.47 cm | 0.981 mm | 13/13 |
| [Port](docs/port/metrics.json) | 7.761 m | 13.24 cm | 0.379 mm | 19/19 |

Rendezvous error measures base position at the end of navigation. Radial offset measures alignment of the two docking interfaces after visual servoing. In the [four initial conditions](examples/comparison.csv), the fixed head latched twice. Visual and fused servoing each latched four times. In the [stair trials](examples/stair_controls.json) both wheeled configurations stopped at the first riser. The coupled gait reached the 350 mm landing in 42 diagonal lifts and descended in 84 single-foot swings. The approach speeds and stopping rules differ between trials.

![First riser and wheel centre trajectories](docs/port/controls.png)

## Where to start reading

- [scene.py](src/wheelleg_nav/scripts/scene.py) and [terrain.py](src/wheelleg_nav/scripts/terrain.py) build the models and worlds.
- [balance.cpp](src/wheelleg_nav/balance.cpp) schedules LQR gains with leg length. [stereo.py](src/wheelleg_nav/scripts/stereo.py) supplies stereo velocity updates.
- [lab.launch.py](src/wheelleg_nav/launch/lab.launch.py) starts SLAM Toolbox or the Nav2 servers. [mission.py](src/wheelleg_nav/scripts/mission.py) coordinates AMCL, NavFn A* and regulated pure pursuit.
- [coupler.py](src/wheelleg_nav/scripts/coupler.py), [latch.cpp](src/wheelleg_nav/latch.cpp) and [gait.py](src/wheelleg_nav/scripts/gait.py) handle visual alignment, contact and foot placement.

Kang Yunrui · College of Future Technology, Harbin Engineering University. Based on the team's wheel-leg CAD and variable-length LQR work. See [NOTICE](NOTICE) for credits and [LICENSE](LICENSE) for Apache-2.0 terms.

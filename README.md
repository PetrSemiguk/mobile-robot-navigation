# Mobile Robot Navigation in CoppeliaSim

[![tests](https://github.com/PetrSemiguk/mobile-robot-navigation/actions/workflows/tests.yml/badge.svg)](https://github.com/PetrSemiguk/mobile-robot-navigation/actions/workflows/tests.yml)
![Python](https://img.shields.io/badge/python-3.8%2B-blue)
![CoppeliaSim](https://img.shields.io/badge/sim-CoppeliaSim-orange)
![License: MIT](https://img.shields.io/badge/license-MIT-green)

**Click a point on the map and the robot drives there by itself.** This is a complete
navigation stack for a four-wheel skid-steer robot simulated in CoppeliaSim. It builds an
occupancy grid straight from the scene geometry, plans with A\*, follows the path with
a look-ahead controller and handles unexpected obstacles with a layered reactive
fallback. A PyQt5 operator console runs all of it.

![demo](docs/media/demo.gif)

<sub>Demo at 4× speed · Coursework report: [docs/report.pdf](docs/report.pdf)</sub>

---

## Highlights

- **Automatic mapping from the scene.** Every shape's triangle mesh is sliced at the robot's
  height band (0.04–1.2 m) and rasterised into a 5 cm occupancy grid. The floor drops out and walls
  stay in, with no manual labelling. Rotated and thin partitions come out right.
- **Optimal grid planning.** 8-connected A\* with an admissible Euclidean heuristic runs on
  a configuration-space map, inflated by the robot radius plus a safety margin. Diagonal moves
  can't cut corners.
- **Path smoothing.** Greedy line-of-sight shortcutting turns 100+ grid cells into 3–6 waypoints.
- **Look-ahead path follower** (in the spirit of pure pursuit). It uses a saturated P heading
  controller, slows down in curves and near the goal, and has a turn-in-place mode with hysteresis.
- **Layered obstacle handling:**
  1. it slows down in proportion to the front proximity reading;
  2. on a persistent blockage it writes the obstacle into the map and **re-plans**;
  3. a stuck watchdog forces re-planning and aborts with a clear status after repeated failures.
- **Self-calibrating drive convention.** The controller compares the actual direction of motion
  with the assumed heading and flips the sign convention if they disagree, instead of relying
  on a magic constant.
- **Operator console:** a live camera feed, proximity bars, WASD tele-operation that overrides
  autonomy instantly, an emergency stop (SPACE), snapshots, and manual obstacle marking on the map.

![screenshot](docs/media/screenshot.png)

## Architecture

```mermaid
flowchart LR
    subgraph Sim[CoppeliaSim]
        S[Scene shapes]
        R[Robot: 4 joints, camera, 3 proximity sensors]
    end
    S -- meshes / bboxes --> M[SceneMapper<br/>occupancy grid]
    M --> I[C-space inflation<br/>+ manual marks]
    I --> P[A* + shortcutting]
    UI[Map click / map edit] --> P
    P -- waypoints --> F[Look-ahead follower<br/>30 Hz]
    R -- pose, proximity --> F
    F -- wheel velocities --> R
    F -- blockage / stuck --> I
```

The control loop runs at **30 Hz**: read pose and sensors, then decide (manual override, e-stop
or path following), then send wheel commands. Planning runs on demand: on a goal click, a map
edit, a detected blockage or a stuck recovery.

### Kinematics

Both wheels on each side get the same command, so the platform behaves as a differential drive:

$$v = \frac{r(\omega_L+\omega_R)}{2}, \qquad \omega = \frac{r(\omega_R-\omega_L)}{W}, \qquad \dot x = v\cos\theta,\ \dot y = v\sin\theta,\ \dot\theta = \omega$$

### Control law

$$e = \mathrm{wrap}\big(\operatorname{atan2}(y_t-y,\,x_t-x)-\theta\big), \qquad \omega_{cmd} = \mathrm{clip}(K e,\ \pm\omega_{max})$$

$$v_{cmd} = v_{ref}\cdot s_{prox}\cdot \max(0.25,\cos e)\cdot \min\!\left(1,\ \tfrac{d_{goal}}{0.5}+0.25\right)$$

### Key parameters

| Parameter | Value | Parameter | Value |
|---|---|---|---|
| Control loop | 30 Hz | Grid resolution | 0.05 m |
| Height slice | 0.04–1.2 m | Inflation | R_robot + 0.05 m |
| Look-ahead | 0.40 m | Heading gain K | 2.4 |
| Turn command limit | 3.0 rad/s | Goal tolerance | 0.14 m |
| Turn-in-place / resume | 1.0 / 0.35 rad | Slow / stop distance | 0.55 / 0.22 m |
| Stuck window / displacement | 3 s / 0.06 m | Re-plan limit | 5 |

All of them live in [`src/robot_nav/config.py`](src/robot_nav/config.py).

## Getting started

**Requirements:** Python 3.8+ and [CoppeliaSim](https://www.coppeliarobotics.com/) 4.x with the
ZMQ Remote API (enabled by default). The project was built with CoppeliaSim Edu.

```bash
git clone https://github.com/PetrSemiguk/mobile-robot-navigation.git
cd mobile-robot-navigation
python -m venv .venv && source .venv/bin/activate   # Windows: .venv\Scripts\activate
pip install -e .
```

1. Open `scenes/arena.ttt` in CoppeliaSim.
2. Run the app (it starts the simulation if it is stopped):
   ```bash
   robot-nav            # or: python -m robot_nav
   ```
3. Click anywhere on the map. The robot plans a path and drives there.

| Input | Action |
|---|---|
| Click on map | Set a navigation goal |
| **Mark obstacles** + click | Add or remove an obstacle cell (an active mission re-plans) |
| W / A / S / D | Manual driving (cancels autonomy) |
| SPACE | Toggle the emergency stop |

> To use your own scene, the robot must be named `/Chassis`, with joints
> `joint_front_left`, `joint_front_right`, `joint_back_left`, `joint_back_right`, plus
> optional `robot_camera`, `prox_front`, `prox_left` and `prox_right` under it.

## Project structure

```
├── src/robot_nav/
│   ├── config.py          # all tunable parameters
│   ├── planning.py        # A*, inflation, shortcutting (pure NumPy, unit-tested)
│   ├── mapping.py         # scene geometry -> occupancy grid
│   ├── robot.py           # ZMQ Remote API wrapper: wheels, pose, camera, sensors
│   ├── __main__.py        # entry point
│   └── ui/
│       ├── main_window.py # operator console + control loop + path follower
│       ├── map_widget.py  # interactive navigation map
│       └── style.py       # dark theme
├── tests/                 # pytest suite for the planning core (runs in CI)
├── scenes/arena.ttt       # CoppeliaSim scene: ~8×6 m room with partitions and boxes
└── docs/                  # report (PDF), demo GIF, screenshot
```

## Tests

```bash
pip install -e ".[dev]"
pytest
```

The planning core has no simulator or GUI dependencies, so GitHub Actions tests it on every push.

## Limitations and future work

- **Localization** uses the simulator's ground-truth pose, standing in for an external
  positioning system. The whole interface is one `get_pose()` call, so an onboard estimator
  (odometry plus lidar EKF, or AMCL on the same grid) can replace it without touching the
  planner or the controller.
- **Moving obstacles** are only handled reactively. A velocity-aware local planner such as
  the Dynamic Window Approach would anticipate them.
- The follower could use full pure-pursuit curvature control for tighter tracking at higher speeds.

## About

Coursework for **6FTC2061 Mobile Robots and Drones**, BEng Robotics and Artificial Intelligence (2026).
Author: **Petr Semiguk**. Released under the [MIT License](LICENSE).


# NexusControl Sim

A desktop simulation and control tool for industrial robot arms. Load any URDF or Xacro model (the default is my own 4-axis arm with a gripper), jog every axis from a teach-pendant style interface, and plan collision-checked routes to a target with inverse kinematics. Joint torques and electrical consumption come from inverse dynamics, so a Fast and an Economic motion profile can be compared by time, energy and cost before the robot moves.

*Endüstriyel robot kolları için masaüstü simülasyon ve kontrol yazılımı. Arayüz Türkçe ve İngilizce kullanılabilir.*

![The robot arm in its idle pose, with the jog panel on the left and live power on the right](docs/idle.png)

| Planning a route over an obstacle | The same route after it was played, with the tool's trail |
|---|---|
| ![Six-step route around a red obstacle](docs/route.png) | ![Blue trail going up, over the obstacle and down to the target](docs/trail.png) |

## Features

- **Any robot model:** URDF and ROS / ROS 2 Xacro files. `package://` paths, missing meshes and ROS 2 `$(find-pkg-share …)` are resolved without a ROS installation. Joints (revolute, prismatic, more than 6 axes, grippers with `<mimic>` jaws), the end effector, a robot stand and the reach are detected automatically. Links without `<inertial>` get a mass and inertia estimated from their convex hull. A model can define its idle pose in `config/initial_positions.yaml` (the ros2_control / MoveIt format); the robot starts there and returns to it with Go home and after an E-stop reset. Without the file every joint starts at zero.
- **Manual control (jog):** per-axis −/+ jog at 1 / 10 / 100 % speed, drag or type an exact value, undo/redo. The forward kinematics report shows joint values, the TCP position and the 4×4 homogeneous transform.
- **Target and inverse kinematics:** pick a point on the top-view reach map or type X/Y/Z. IK is solved from several seeds within the joint limits and the most accurate collision-free solution wins.
- **Collision-aware routes:** before a route can run, every pose on it is checked against self-collision, the stand, the floor and an obstacle, and the joint-space path between poses is sampled against the stand, the floor and the obstacle. If the direct path hits the obstacle, the planner climbs over it at increasing heights, follows an arc around the base and descends. Routes appear on a timeline; clicking a stop plays every step up to it.
- **Emergency stop:** contacts (obstacle, self, stand, floor) and motor overload (a joint stalled at its torque limit) are checked at 20 Hz while the robot moves and trigger an E-stop that locks the controls. A mushroom E-stop button triggers it manually.
- **Energy and cost:** joint torques from inverse dynamics (gravity, inertia, Coriolis), with the payload as a point mass at the TCP. Electrical power = mechanical power / efficiency + copper loss + standby. Motors can be sized automatically from the robot's weight or entered as a total power or as per-axis nameplate data (servo/stepper, torque, gear ratio). Fast (trapezoidal velocity) and Economic (S-curve) profiles are compared by time, Wh, peak power and cost, with a warning for axes whose torque limit would be exceeded. A live power graph and kWh/cost counter run all the time.
- **3D view:** an OpenGL 3.3 renderer (ModernGL) in its own thread, drawing only when the scene changes, with supersampled quality presets and a swept-volume trail.

## Running

Python 3.10 or newer and a graphics driver with OpenGL 3.3 are required.

```bash
pip install -r requirements.txt
python App/main.py
```

The app writes its settings (language, the model to open at start) to `App/config.json`, which is not tracked.

## Project layout

```
App/
  main.py              window, threads, UI wiring
  render_engine.py     OpenGL renderer (separate thread)
  core/
    simulation_engine.py   PyBullet world, fixed-step physics, obstacle, E-stop reset
    kinematics_engine.py   FK, IK, collision and path checks, route planner, motion profiles
    telemetry_engine.py    mass model, inverse dynamics, motor model, power and energy
    robot_loader.py        URDF/Xacro resolving, mass estimation, joint/stand/reach detection
  ui/                  pages (jog, target, energy, model, settings) and widgets
  locales/             tr.json, en.json
robot_kol_description/   default robot model: 4-axis arm with a rack-and-pinion gripper (URDF, Xacro, meshes, idle pose)
docs/                    screenshots
```

## Notes

This is a simulation: energy and torque figures come from a physical model of the URDF and the motor data you enter, not from measurements on a real robot.

## License

The NexusControl Sim code is released under the [MIT License](LICENSE). The robot arm in `robot_kol_description/` is my own design and is not covered by the MIT License (see its `package.xml`).

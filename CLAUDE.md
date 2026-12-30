# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

ROS 2 Humble workspace with a single package, `my_delta_robot`, whose root is `src/` itself (so C++ nodes are in `src/src/`). It is a simulation only: output ends at `/joint_states`, with no hardware control, homing, or safety layer.

## Commands

The ROS environment must already be active (sourced, or the ROS Conda env) and its `python3` must have NumPy; `build.zsh` checks this and pins that interpreter for CMake.

```bash
./build.zsh                 # colcon build --symlink-install, this package only; extra args go to colcon build
./build.zsh --test          # build, then run all tests
./run.zsh control           # nodes + RViz + Tkinter GUI (also: display = no GUI, headless = no GUI/RViz)
./run.zsh headless circle_radius_mm:=40.0        # launch args follow the mode
ros2 run my_delta_robot user_interface_node.py   # terminal UI (source install/setup.zsh first)
```

Single tests:

```bash
# C++ (gtest; rebuild first)
./build/my_delta_robot/test_delta_robot --gtest_filter='ShapePath.*'
# Python (no build or ROS needed)
python3 src/test/test_python_helpers.py UiConfigTest.test_cartesian_joystick_message_mapping
```

No linter or formatter is configured (C++ follows default `clang-format` style); C++ builds with `-Wall -Wextra -Wpedantic`.

## Architecture

Topic tables are in `README.md`; sequence diagrams are in `docs/software_architecture.md`.

**Motion ownership.** `main_node` is the only owner of the current TCP and the only publisher of `/joint_states`. The start fields in `LinearSpeedXYZ` are ignored except for a stale-start warning. It runs one motion at a time (`MotionMode`: idle, trajectory, or jog). Lines and circles are fully planned at 1 ms samples, every sample is checked through IK before motion starts, and `TrajectoryPlayer` then picks samples by steady-clock elapsed time. Jogging skips the planner: `JogSession` integrates one step per tick, each step is IK-checked, and the jog stops if the UI does not refresh the command within 300 ms.

**Shape sequencing.** `draw_node` turns a `Posicionxyz` request into line/circle steps in a `DrawingSequence` and sends the next one when `/status_delta` reports the previous one done. Between drawings it follows the TCP in `/joint_states`, which becomes the return point. A circle only starts if the TCP is already at `center + (radius, 0, 0)`, so an approach line comes first; lines whose target is already reached are skipped.

**Status strings are the protocol.** `/status_delta` carries `DONE <command>`, `FAILED: <reason>`, or `REJECTED: <command> - ...` (another motion is active and continues); `/drawing_status` carries `STARTED: `, `DONE: `, or `FAILED: <shape> - <reason>`. The formats live in `motion_status.hpp` and `status_protocol.py`, which must change together. `draw_node` recognises its own `DONE`/`REJECTED` by the command text. `FAILED` names no command, so `main_node` must check for an active motion before validating a new command; otherwise a bad command from one client aborts another client's drawing.

**Core library.** `src/delta_robot/` has no ROS dependency, which is what lets the gtests cover it directly. Keep planning, validation, geometry, and state-machine logic there rather than in the nodes.

**Python UIs.** `ui_config.py`, `status_protocol.py`, and `ros_bootstrap.py` must stay importable without ROS because the unit tests import them directly. The executables call `prepare_ros_python_environment(__file__)` before importing `rclpy`, generated messages, or `gui_robot_node`; on macOS this restores library paths, re-executes under ROS's Python, and preloads the message dylibs. Do not move those imports above the call.

## Conventions and coupled values

- Units: ROS messages, node parameters, and `draw_node`/`shape_path.hpp` use mm; the planner, IK, and `main_node`'s TCP state use metres. Convert with `mmtm`/`mtmm` from `common.h`. The robot dimensions in `common.h` are in mm.
- Home TCP is `(0, 0, -375)` mm, and negative Z points down.
- `/joint_states` carries 12 joints. The order of `kJointNames` (`joint_state_config.hpp`) must match the indices filled in `DeltaRobot::createJointStatePositions` and the joint names in the URDF. `act_x/y/z` are the TCP in metres, which is how the GUI reads the live position.
- Some values are duplicated and must be changed together: Z limits (−480 to −375 mm) in `draw_node.cpp` and `ui_config.py`; home position in `joint_state_config.hpp`, `drawing_sequence.hpp`, and `ui_config.py`; default velocity/acceleration in `main_node.cpp`, `bringup.launch.py`, and `ui_config.py`; shape defaults in `draw_node.cpp` and `bringup.launch.py`.
- New messages must be added to `rosidl_generate_interfaces` in `src/CMakeLists.txt`, and new Python files to its `install` rules.
- `bringup.launch.py` is the canonical launcher; `control.launch.py` and `display.launch.py` are thin compatibility wrappers.
- `src/legacy/` is archived ROS 1/experimental code that is not built, installed, or tested. Port code to ROS 2 and add tests before moving anything out of it.

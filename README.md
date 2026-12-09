# Hexa Hip Exoskeleton

A bilateral hip exoskeleton research workspace built around ROS 2 Jazzy and Linux SocketCAN. The recovered source covers sensing, assistive torque, motor I/O, session recording and gait reporting.

## Data path

1. [CAN input](src/hexa_vi_cpp_pkg/src/can_read.cpp) uses a 1 ms polling timer and publishes measurements as ROS messages.
2. [Controller](src/hexa_vi_cpp_pkg/src/control.cpp) uses a 5 ms timer and publishes torque commands. The source includes zero, automatic, semi-automatic, manual and fuzzy modes.
3. [Motor node](src/hexa_vi_cpp_pkg/src/SMC_motor.cpp) passes bilateral targets to the SMC drives over SocketCAN. The [bringup launch](src/hexa_vi_robot_bringup/launch/hexa_vi_app.launch.py) starts those three nodes.
4. [Recorder](src/hexa_vi_cpp_pkg/src/data_gather.cpp) writes position, velocity, torque and IMU data to CSV. [Gait analysis](src/hexa_vi_py_pkg/hexa_vi_py_pkg/gaid_analysis.py) finds peaks and valleys in bilateral hip angles, estimates timing, cadence and step length, and generates a session trend report. Step length is a geometric estimate.
5. The [WebSocket bridge](src/hexa_vi_py_pkg/hexa_vi_py_pkg/websocket_server.py) coordinates setup, recording and report requests. This export uses relative runtime paths and a loopback listener. It disables host shutdown requests. The original workspace used SQLite for session metadata. A blank local database can be initialized by the application.

## Integration milestones

| Period | Contribution |
| --- | --- |
| September–October 2024 | Investigated Raspberry Pi power and startup behavior and tested scripts for starting the operator application. |
| February 2025 | Contributed IMU integration documentation shared across HEXA and NEXA. |
| March–April 2025 | Supported assembly and team walking tests on the HEXA 6 prototype. The ROS and drive work was shared across the team. |
| November 2025 | Delivered CAN integration documentation and coordinated follow-up bench checks for HEXA 6.5. |

These dates describe the integration work. The recovered ROS workspace below documents the team's software architecture.

## Offline walkthrough

```sh
python examples/synthetic_gait_session.py synthetic_gait.csv
```

This example writes a 200 Hz bilateral recording with synthetic movement and the fields used by the ROS recorder. It checks the generated cadence, row count and column layout without opening SocketCAN or starting the motor. The source report node depends on pandas, NumPy, SciPy, matplotlib and ReportLab, with optional Persian shaping support. The portable example only needs Python 3.

## Source and verification

The main tree comes from the ROS 2 workspace in a local image backup. The [reference material](reference) preserves the older driver architecture and the two changed files in a separate recording variant. Both use the same local publication date because the original commit dates are unavailable. The ROS 2 build requires Linux, ROS 2 Jazzy, ament, Curses and Python WebSocket dependencies. Run hardware integration separately with the applicable fixture and check the SocketCAN interface and motor limits first.

The portfolio export was checked offline for Python syntax, package XML and synthetic CSV shape. It does not establish a ROS build, hardware verification, clinical performance or compatibility with a specific patient record. Report branding and local databases are runtime inputs. The [historical append script](reference/historical-append-csv.bash) merged nearby recordings and removed the newer source file. The portfolio bridge keeps original recording files separate. See the report node for the remaining optional asset paths.

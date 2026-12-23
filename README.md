# Robotics and Drone Development Scripts

A collection of personal experiments and utilities related to computer vision,
ArUco marker detection, camera calibration, waypoint navigation, and drone simulation.

## Featured project: ArUco Precision-Landing Visualizer

The [ArUco visualizer](aruco-landing-visualizer/) is a standalone computer-vision
utility for detecting fiducial markers from a webcam or recorded video. With a
camera calibration file, it can also estimate marker pose.

- [Project documentation](aruco-landing-visualizer/README.md)
- [Python visualizer](aruco-landing-visualizer/aruco_landing_visualizer.py)
- [Camera calibration utility](aruco-landing-visualizer/calibrate_camera.py)
- [Tests](aruco-landing-visualizer/tests/)

## Repository contents

The older top-level Python files are experimental examples covering camera tests,
ArUco detection, waypoint navigation, and DroneKit/Pymavlink experiments. They are
provided as historical development material and are not a maintained flight stack.

## Safety notice

**Do not run the legacy flight-control scripts on a real aircraft without a full,
independent engineering review.** Some scripts can arm a vehicle, initiate takeoff,
send navigation commands, change flight modes, and command return-to-launch.
They may behave differently across autopilot firmware, vehicle configurations,
sensors, and environments.

Start with simulation (SITL), remove propellers for bench tests where appropriate,
use a controlled test area, and follow the airframe and autopilot manufacturer's
safety procedures. The visualizer subproject itself is perception-only and does not
send MAVLink commands.

## Licensing

The MIT License in [aruco-landing-visualizer/LICENSE](aruco-landing-visualizer/LICENSE)
applies only to that subproject. The older root-level scripts are not covered by
that license unless separately stated. Please do not assume permission to reuse them.

## Contributions

Contributions to the visualizer are welcome. See
[CONTRIBUTING.md](aruco-landing-visualizer/CONTRIBUTING.md) for scope, testing, and
safety expectations.

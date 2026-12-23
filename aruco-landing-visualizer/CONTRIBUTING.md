# Contributing

Thanks for considering a contribution.

## Scope

This project focuses on camera-based ArUco detection, calibration, pose visualization,
and reproducible offline testing. It intentionally does not command a drone or connect
to a flight controller.

## Before opening a pull request

1. Open an issue for larger changes so the approach can be discussed.
2. Keep changes focused and explain the problem they solve.
3. Add or update hardware-independent tests where possible.
4. Run:
   ```bash
   python -m compileall -q .
   python -m unittest discover -s tests -v
   ```
5. Document camera, OpenCV, and calibration assumptions.

## Safety

Do not add automatic arming, takeoff, landing, or flight-mode commands to this visualizer.
Do not include credentials, private camera footage, telemetry logs containing personal
or operational data, or proprietary code. Any future flight-controller integration
should be a separate, clearly documented project with simulation-first tests and
independent safety review.

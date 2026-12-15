# Support

## Where to ask

- **Bug reports and feature requests**: open an issue in the
  [GitHub issue tracker](https://github.com/jyhuh/Unity-FlightDynamics-6DoF/issues)
  using the provided templates. This is currently the support channel for both
  the open-source repository and the Unity Asset Store package.
- **Documentation**: start with the [README](README.md), the
  [`docs/`](docs/) guides, and the PDF manual shipped in the package under
  `Documentation/FlightDynamics6DoF_Manual.pdf`.
- **Known limitations**: check the "Known Limitations" section of the README
  and [`docs/roadmap.md`](docs/roadmap.md) before reporting a modeling gap;
  several are already tracked there.

## What to include in a bug report

- Unity version and operating system
- Install type: Asset Store `.unitypackage`, UPM tarball, or repository clone,
  plus the package version
- Airframe preset and fidelity level (L0-L3), and whether the standalone C#
  autopilot or PX4 SITL was in control
- Steps to reproduce, expected vs. actual behavior, and any Console errors
  (full stack traces help)

## Empty scenes and auto-bootstrap

Pressing Play in a scene with no `FlightDynamicsVehicle` does not populate
your scene. Auto-bootstrap runs only in this package's demo scenes. To opt a
project in, set the PlayerPrefs key
`FlightDynamics6DoF.AutoBootstrapEmptyScene` to `1`, or build the environment
explicitly via `Tools > FlightDynamics 6-DOF > Quick-Build 3D Demo Scene Now`
or `FlightSimulationManager.SpawnCompleteSimulationEnvironment(...)`.

## Scope

Support covers installation, the demo scene, the editor workbench, and defects
in the shipped package. It does not cover custom airframe tuning for a specific
real aircraft, PX4/QGroundControl/ROS 2 installation on your machine beyond the
setup guides in `docs/`, or safety certification for real flight. This is a
simulation tool; do not use its outputs as the sole basis for flying a real
vehicle.

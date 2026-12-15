# Changelog

All notable changes to FlightDynamics 6-DOF: Drone & UAV Suite are documented here.
The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased]

### Fixed
- `scripts/build-and-package.sh` no longer silently copies a net10.0 DLL (which Unity cannot load) when the Unity netstandard reference or Roslyn compiler is missing; it now fails fast with a clear error. `UNITY_EDITOR` and `CSC_DLL` can be overridden via environment variables.
- Build script now warns explicitly when Unity wrapper verification is skipped.

### Added
- README test badge no longer claims a static passing count. (A GitHub Actions workflow to run the suite in CI is proposed in the PR description; it must be added by the repository owner because the GitHub App lacks workflow-file permission.)
- "Known Limitations" section in README summarizing current modeling scope (single-point landing gear, shared gain table across 400 Hz/50 Hz controllers, static mass properties, no battery-sag/slew-rate modeling, no multi-dimensional aero tables, validation status).

## [0.1.0] - 2026-11-22

### Added
- Initial public release: 5-module aerodynamic solver pipeline, 400 Hz multi-fidelity 6-DOF RK4 engine, standalone C# SO(3)/TECS autopilot, MAVLink v2 / PX4 SITL / ROS 2 bridge, and editor engineering workbench.

# Architecture (draft)

This document is intentionally a directory-level proposal, not an approved specification.

- cafeos/: orchestration and application-level logic
- interfaces/: shared contracts
- modules/manipulation/: arm and gripper adapter
- modules/navigation/: serving robot adapter
- modules/perception/: sensor and perception adapter
- modules/kiosk/: customer-facing application
- simulation/: optional simulation backends
- ros2_ws/src/: ROS 2 package source
- config/: configuration examples
- tests/: module and integration tests

Database, API, message types, recipe definitions, quality criteria, process transitions and physical hardware behavior are undecided. Agree on contracts before implementation. Default setup must not connect or move hardware.

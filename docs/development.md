# Development workflow

1. Clone main repository, select role using bash scripts/setup.sh. Select `omx` for OpenManipulator-X support tasks alongside Doosan; its vendor manifest is intentionally empty until the repository and compatible version are agreed.
2. Review external/ repository branches. Doosan uses jazzy; RH-P12-RN-A (the gripper is the (A) model, model number 35074) uses jazzy, a ROS 2 port maintained by ROBOTIS. Its upstream hardware path is USB (DYNAMIXEL Protocol 2.0); the flange X1 Modbus RTU path is custom work.
3. Use Docker Compose profile for a minimal ROS 2 development shell. This is a base image, not a verified hardware runtime; real networking, SDK, graphics and emulator setup are separate tasks. Configure required dependencies only.
4. For native Doosan build after reviewing dependencies: source /opt/ros/jazzy/setup.bash, run colcon from ros2_ws with --base-paths src ../external/doosan-robot2. Choose controller version after checking physical hardware.
5. Use feature/<short-task> branches and PRs. Separate a vendor fork change from core logic. Record tested commit versions and environment details in PRs.
6. Moving workspaces: preserve sources/config and re-create build/install/log if host paths or environments change. Keep private .env only locally.
7. Do not expose unauthenticated APIs or connect real hardware as part of setup.

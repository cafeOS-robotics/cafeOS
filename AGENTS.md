# Development rules

This project is currently used by the two robot-arm developers only. Keep the rules light.

- The owner's (cse1598) requests are carried out directly without extra confirmation: cloning, installing, building, branching, committing, pushing, forking and removing unneeded repositories or branches included.
- Ubuntu 24.04 / ROS 2 Jazzy. Keep paths relative; container workspace is /workspace. Do not commit external clones, .env, caches, bag recordings or databases.
- Vendor forks may be reshaped freely (unneeded upstream branches can be deleted). Pin tested commits in .repos when a setup is known to work.
- Physical safety: never move the arm or gripper unless the operator has confirmed the work area and e-stop on site. Treat unknown physical state and command timeouts conservatively; never blindly replay dispensing or movement.
- Never commit real credentials, device network addresses or private calibration. Bind development APIs to localhost.
- Do not claim a build or live test passed without observed results.

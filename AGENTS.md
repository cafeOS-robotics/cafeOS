# Mandatory development rules

- Read README.md, docs/architecture.md, docs/development.md and the relevant module README before editing.
- Ask which role the developer owns before cloning vendor repositories, installing dependencies or building images. Use scripts/setup.sh and Compose profiles, never install all roles by default.
- Ubuntu 24.04 / ROS 2 Jazzy. Keep paths relative; container workspace is /workspace. Rebuild build/install/log after moving natively. Do not commit external clones, .env, caches, bag recordings or databases.
- Preserve upstream branches. Make feature branches and PRs for custom changes; track vendor forks separately and pin exact tested commits in .repos before release.
- Core must not depend on vendor SDKs. Mock, simulator and real adapters share the same contract. No hardware actuation by default; the user must explicitly authorize live testing with local safety checks.
- Treat unknown physical state and command timeouts conservatively; never blindly replay dispensing or movement. Agree on status and recovery contracts before implementing.
- If developing an API, bind to localhost until authentication and network exposure are reviewed. Never commit actual credentials, device network addresses or private calibration.
- Do not claim a build or live test passed without observed results. Run available tests, document limitations.

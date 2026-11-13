# Repository Guidelines

## Project Structure & Module Organization

`My project/` is the Unity 6000.0.62f1 Quest project. Open `Assets/Scenes/ArmPiScene.unity`; StickGrip is the active cockpit. ArmPi runtime, articulated models, prefabs, and calibration live in `Assets/PuppyPi/ArmPi/`. Shared grab, placement, and MJPEG code remains directly under `Assets/PuppyPi/`.

Unity tests live in `Assets/PuppyPi/Tests/{EditMode,PlayMode}/`; scene/model/build utilities live in `Assets/Editor/`. Asset tools and portable NUnit tests live under `tools/`. Read `README.md` and `docs/armpi/`; backend changes are delivered through `patches/armpi_joint_v1.*`.

## Build, Test, and Development Commands

Run commands from the repository root.

- Open `My project` in Unity Hub, load `ArmPiScene`, and press Play. Connection is explicit.
- Run Unity's Test Runner for EditMode and PlayMode. On Windows, use `powershell -NoProfile -File tools/run_unity_tests.ps1 -Mode EditMode`, then `-Mode PlayMode`.
- `python3 tools/armpi_core_tests/run.py` runs production C# core fixtures with .NET 10 and cached Unity NUnit.
- `python3 -m unittest discover -s tools/assets/tests -v` tests the asset pipeline.
- `python3 tools/assets/fetch_robot_assets.py --verify-only` checks pinned sources; `python3 tools/assets/validate_robot_assets.py` validates generated geometry.
- Select Android, then **ArmPi > Build Quest development APK**. Output: `.local/quest/ArmProQuest.apk`.

## Coding Style & Naming Conventions

Use four-space indentation. Preserve the `PuppyPi` namespace and assembly identities for Unity serialization compatibility. C# uses PascalCase types/methods/properties, camelCase serialized fields, and underscore-prefixed private fields. Python uses snake_case and UPPER_CASE constants. No repository-wide formatter is configured. Preserve retained `.meta` files and GUIDs; follow Git LFS attributes for binary assets.

## Testing Guidelines

Unity uses NUnit/Test Framework with `*Tests.cs`; Python uses `unittest` with `test_*.py`. Cover changed input ownership, ACK, timeout, tracking loss, reconnection, and calibration boundaries. Reports go to ignored `TestResults/`. Do not treat software/mock results as Quest, ROS graph, or hardware validation.

## Commit & Pull Request Guidelines

Use concise Korean or English change summaries. Keep commits focused. PRs should explain behavior, relevant issues, validation, hardware limitations, and cockpit screenshots/video when applicable.

## Robot Integration

Protocol v3 uses UDP 5001, discovery 5002, rosbridge 9090, and camera HTTP 8080. Preserve neutral-ACK/new-grab, exclusive arm input, capability checks, and emergency stop. The local backend is `.local/ArmPro_Cpp_ROS2`; do not deploy or move hardware without explicit authorization. Keep provisional mount and unresolved physical gripper calibration clearly identified.

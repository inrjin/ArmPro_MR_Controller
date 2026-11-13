# ArmPi asset pipeline

Run commands from the repository root. The original manufacturer files remain unchanged under `.local/robot_assets/source`; generated geometry and metadata live under `.local/robot_assets/generated`. Unity assets are copied to `My project/Assets/PuppyPi/ArmPi/Models/Generated` without replacing `.meta` files or prefab overrides.

## Sources and integrity

- Arm: official [Hiwonder/ArmPi-FPV](https://github.com/Hiwonder/ArmPi-FPV/tree/5ab5b48bd79ab9ef58ac5fb388dd551cce493eed/src/armpi_fpv_descrption), commit `5ab5b48bd79ab9ef58ac5fb388dd551cce493eed`. The pinned manifest records SHA-256, Git blob SHA-1, byte count and URL for all 20 description files, including 14 binary STL meshes and the URDF.
- Chassis: the [manufacturer's public STEP download](https://drive.google.com/file/d/1Q-_Cj_QCy6KMw5whQZypYPddr5NELX1o/view), linked through its [Black Mecanum Wheel Chassis documentation](https://docs.hiwonder.com/projects/Black-Mecanum-Wheel-Chassis/en/latest/). Size: **111,028,417 bytes**. SHA-256: `68b44f2bb2bd043cdd185635d7735bb6160eb348ce56df14e4507b0d24419229`.

The source directory spelling `armpi_fpv_descrption` is preserved. URDF `package://armpi_fpv_description/` references are resolved explicitly. The arm package declares BSD; a separate redistribution license for the chassis CAD was not found. This pipeline performs local conversion and no publication.

## Fetch or reuse sources

```bash
python3 tools/assets/fetch_robot_assets.py
python3 tools/assets/fetch_robot_assets.py --verify-only
```

For an existing official package and STEP, avoid downloading again:

```bash
python3 tools/assets/fetch_robot_assets.py \
  --arm-source-dir /path/to/Official_Source/armpi_fpv_descrption \
  --chassis-source-file '/path/to/Mecanum-Wheel_Chassis.stp'
```

`--output` and `--cache-dir` select alternative locations. Valid cache files are reused. Verification checks size, SHA-256, arm Git blob IDs, and the STEP `ISO-10303-21;` signature. Downloads use temporary files and only become cache entries after verification. Public redirects/confirmation forms are handled; login or permission pages fail. A changed source hash is rejected rather than silently adopted. `--verify-only` performs no writes or network access.

## Regenerate geometry

Fetching, arm conversion and the cache path use Python 3.9+ standard libraries. STEP tessellation requires **Gmsh 4.15.2** (`tools/assets/requirements.txt`). An existing compatible isolated Python environment can be used directly:

```bash
/path/to/gmsh-python tools/assets/convert_robot_assets.py \
  --unity-output 'My project/Assets/PuppyPi/ArmPi/Models/Generated'
```

The existing environment used during implementation was `work/asset_search/cadvenv/bin/python` inside the supplied Codex conversation directory. Its Python was 3.9.6 and Gmsh 4.15.2. No new package installation was needed.

The previously approved static chassis preview can accelerate conversion when its exact pinned OBJ hash and source metadata match:

```bash
python3 tools/assets/convert_robot_assets.py \
  --chassis-preview-cache /path/to/Unity_Chassis_Preview \
  --unity-output 'My project/Assets/PuppyPi/ArmPi/Models/Generated'
```

`--source`, `--output`, and `--arm-only` support isolated work. Gmsh meshing is not byte deterministic: regenerated tessellation can vary slightly while the source hash, solid partition, axes and bounds remain equivalent. Do not use a generated OBJ checksum as a substitute for the pinned source checksum.

## Coordinates and articulation

Arm STL coordinates remain metres. Link meshes use canonical Unity local coordinates `(-URDF Y, URDF Z, URDF X)`, with winding reversed for the reflection. Visual origins are **not baked**. `arm_urdf.json` retains raw ROS `origin_xyz`, fixed-axis `origin_rpy`, joint axis, parent/child, limits and mimic relationships. It includes all 16 links and 15 joints, including camera and `grasping_frame`. The builder converts fixed transforms and axial rotation signs explicitly.

Chassis STEP coordinates are millimetres. The recorded transform is:

```text
Unity x = (CAD X - footprintCentreX) * 0.001
Unity y = (CAD Z - minimumZ) * 0.001
Unity z = -(CAD Y - footprintCentreY) * 0.001
```

CAD `-Y` is the **provisional display front**. It is not a measured hardware motor assignment. Geometry identifies the central 297 mm shell, four coaxial 52 mm hub candidates, and nine paired rollers around each hub. The resulting partition is Body=159 solids and each wheel=24 solids, conserving all 255 solids exactly once. Motors and inboard fittings stay in Body. A changed decomposition fails instead of reusing volume numbers.

Chassis OBJ vertices are global canonical positions. Each wheel pivot is at its roller axis centre; the mesh child translates by `-pivot_xyz` to preserve world geometry. All display wheel axes are Unity `+X`. Arm mounting, chassis front, gripper endpoints and physical collision clearances require hardware calibration. Mount previews are labeled provisional; backend kinematic dimensions are not stretched to fit visuals.

## Validation and outputs

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tools/assets/tests -v
python3 tools/assets/validate_robot_assets.py
```

The validator checks source hashes, all 19 OBJ files, finite coordinates/normals, face indices, winding alignment, nondegenerate exported faces and conservation of chassis solids. Reports go to `TestResults/robot_assets/validation.json`. `ASSET_SOURCES.json`, `arm_urdf.json`, and `chassis_groups.json` record original sources, converter versions/checksums, units, matrices, group evidence and generated checksums.

The selected cache conversion contains 216,836 arm triangles and 341,418 valid chassis triangles; 10 degenerate chassis faces were explicitly omitted. CAD tessellation has open/nonmanifold edges and is a **visual mesh**, not a validated collision solid. Renderer/FK/prefab tests are separate Unity checks. Software geometry validation does not establish real robot accuracy or collision safety.

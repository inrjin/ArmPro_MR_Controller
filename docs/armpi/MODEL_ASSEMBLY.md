# ArmPi Pro articulated model assembly

The model builder uses the official FPV description at `5ab5b48bd79ab9ef58ac5fb388dd551cce493eed` and the verified chassis STEP SHA-256 `68b44f2bb2bd043cdd185635d7735bb6160eb348ce56df14e4507b0d24419229`. Source originals remain unchanged. See the generated `ASSET_SOURCES.json`, `arm_urdf.json`, and `chassis_groups.json` for hashes, units, and every solid assignment.

After asset conversion, run **ArmPi → Rebuild official articulated model prefab**, or `-executeMethod BuildArmPiModel.Run` in Unity batch mode. Output is `Assets/PuppyPi/ArmPi/Prefabs/ArmPiPro.prefab`. Rebuild reconciles named generated objects and updates existing Mesh assets, preserving GUIDs, calibration settings, unrelated children, and source materials. The existing ArmPi scene configurator instantiates the prefab.

## Coordinates and hierarchy

All mesh coordinates are metres. Canonical Unity coordinates use `(-ROS.y, ROS.z, ROS.x)` for positions. The builder reads canonical OBJ data directly into Unity Mesh assets; it does not depend on an OBJ importer adding another reflection. Rotation axes are axial vectors and use `(ROS.y, -ROS.z, -ROS.x)`.

Each of the 15 URDF joints has separate `Origin_<joint>` and `Pivot_<joint>` objects. Fixed `xyz/rpy` stays on the origin; only the pivot rotates. All 16 links, 14 visual meshes, camera, TCP, and six gripper branches remain present. URDF tool-forward `+Z` maps to local Unity `+Y`, exposed as `TcpForwardWorld`.

The explicit URDF-to-backend transform is ROS `Rz(-π/2)`, equivalent to Unity yaw `+90°`. URDF q1…q4 equal backend q1…q4. No second joint3 servo inversion is applied. The shoulder offsets sum to 0.064605 m and wrist-to-TCP offsets to 0.16331 m.

`VisualScaleRoot` enlarges appearance. Its unit-scale sibling `BackendAnchor` follows the rendered arm base and is used by input mapping. Placement parents must keep unit world scale; invalid placement scale disables physical control. Changing provisional mount position or display scale does not change physical FK coordinates.

## Provisional geometry decisions

`ArmMountCalibration.asset` records mounting, forward convention, source identity, and gripper appearance independently. Placement `(0.00007025, 0.0929551, 0.0667921)` m is a CAD-derived manufacturer reference, not a measured mounting transform: chassis deck height plus factory 8 mm spacers, and horizontal centering of the original FPV mainplate. Hole alignment remains unverified. See [the physical assembly research](PHYSICAL_ASSEMBLY_REFERENCE.md). Chassis display-forward is source CAD `-Y`; wheel motor assignment and physical front remain unverified. No commanded wheel integration changes robot world pose.

The complete FPV base is retained because the manufacturer's assembly Step 7 explicitly mounts the full FPV plate/Pi unit over the mecanum chassis. The earlier suggestion to hide the original base is rejected. Its complete source bounds are approximately 177×288×52 mm; its main 2 mm plate alone is 155×277 mm. Source axes and the fixed URDF-to-backend rotation must be applied before comparing those dimensions to the chassis. No source geometry is removed or stretched.

The independent target preview hides its chassis and fixed FPV base renderers to avoid coplanar overlap with the reported model. Their hierarchy and meshes remain intact. The reported instance retains the complete base; moving target links remain visible. This display role is separate from physical assembly configuration.

Backend gripper servo endpoints 75/450 first map to normalized 0…1. Visual URDF angle is a separate profile. Mesh inspection found outer-jaw gaps of approximately 53.3 mm at -1.57 rad, 0.94 mm at 0, and overlapping jaws for positive angles. Candidate visual endpoints -1.4/0 rad are exercised only by temporary geometry tests and explicitly named candidate render artifacts. Manufacturer pulse references differ from the current backend, so the pulse-gap mapping remains unresolved; no user-supplied number is assumed. Product mapping stays disabled and the candidate is not adopted. Visual agreement or a nominal maximum opening does not constitute servo calibration.

## Verification

`tools/validate_armpi_model_fk.py --repo <robot-checkout> --output docs/armpi/backend_fk_reference.json` compiles the robot's actual pure C++ FK in a temporary directory. Nine individual-axis, home, and asymmetric samples include source hashes. Unity tests compare hierarchy TCP/pitch against these values at 1 mm/1° software tolerances, plus mimic transforms, wheel grouping, scale separation, target materials, and idempotent rebuilds. Physical/Quest accuracy remains a separate validation step.

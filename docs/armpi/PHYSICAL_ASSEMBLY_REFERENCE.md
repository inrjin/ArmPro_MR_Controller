# Manufacturer assembly and CAD reference

Research date: 2026-11-05. The latest instruction is to research the references directly, rather than require the user to supply mounting numbers. Manufacturer assembly facts, CAD deductions, and physical calibration are distinguished below.

## Confirmed manufacturer configuration

The complete FPV plate, Raspberry Pi structure, and arm remain installed above the mecanum chassis. The manufacturer's assembly Step 7 shows that whole unit lowered onto the chassis standoffs. Therefore **retain the original FPV base**; the earlier proposal to hide it is rejected. This is an intentional layered assembly, not evidence that one original base should be deleted. [Manufacturer Step 7](https://docs.hiwonder.com/projects/ArmPi_Pro/en/latest/_static/media/chapter_1/section_2_1/07.jpg).

Step 1 explicitly identifies M4×8 double-pass copper columns between the two assemblies. The 8 mm spacer length is a manufacturer reference; the screenshot is not a measurement of the complete mounting transform. [Manufacturer Step 1](https://docs.hiwonder.com/projects/ArmPi_Pro/en/latest/_static/media/chapter_1/section_2_1/01.jpg).

Both images were downloaded to `TestResults/research_assets/` and visually inspected. They show the retained full plate and spacer arrangement. The current software profile sets `showFpvBase=true` and `baseConfigurationReferenceVerified=true`; it does **not** set `mountVerified=true`.

## Numeric CAD deduction

Inputs are the pinned official FPV `base_link.STL` and the canonical `Chassis/Body.obj` regenerated from the verified STEP. `mount_geometry_evidence.json` records input hashes, dominant horizontal surfaces, complete planar boundary-loop summaries, the formula, and its assumptions.

| Quantity | Geometry result | Interpretation |
|---|---:|---|
| FPV mainplate underside | raw URDF z≈0 m | Largest lower plate surface, about 361 cm² |
| FPV mainplate upper surface | raw URDF z=0.002 m | Original 2 mm plate; about 381 cm² |
| FPV mainplate outline | 155.145×276.603 mm | Main plate, not the larger complete base-link bounding box |
| Mainplate outline center | raw X=-0.07025 mm, Y=-66.7921 mm | Relative to the arm's original URDF origin |
| Chassis upper mounting deck | canonical Unity Y=84.9551 mm | Dominant 296.45 cm² horizontal surface |
| Chassis deck underside | canonical Unity Y=82.9551 mm | Confirms a separate 2 mm plate |
| Small-hardware maximum | Unity Y≈88.9435 mm | Excluded from the mounting-plane calculation |

The fixed URDF/backend alignment is ROS `Rz(-π/2)`. Combining it with standard ROS→Unity conversion maps a raw FPV point to `(rawX, rawZ, rawY)`. Centering the original mainplate over the canonical chassis footprint gives the preview translation:

```text
mount.x = -(-0.00007025)                       = 0.00007025 m
mount.y = chassis_deck_top + 0.008 - plate_z0  = 0.0929551 m
mount.z = -(-0.0667921)                        = 0.0667921 m
rotation = (0°, 0°, 0°) under the established provisional chassis front
```

These are **CAD-derived manufacturer-reference values**, not measured robot calibration. The calculation assumes parallel plates, standoffs seated on the identified deck, and horizontal centering. It does not prove that every bolt center corresponds between the two source versions.

## Hole-pattern and version limits

The STL contains multiple 4.2 mm circular holes, elongated slots, and hardware surfaces. The chassis deck projection contains slots, boundary notches, and several other mounting patterns. The planar loops do not establish a unique matched ten-standoff bolt pattern by themselves. Front direction remains the documented CAD display convention, not a verified motor/frame assignment.

The complete FPV base bounding box is about 177×288×52 mm; the actual mainplate is narrower and slightly shorter. Those raw-source axes must be transformed before comparison. Shape bounds, mounting planes, and overall footprint must not be substituted for each other. No original geometry is stretched, trimmed, or deleted to force a match.

## Gripper reference boundary

The nominal manufacturer maximum jaw opening is not a servo-pulse-to-gap calibration. Official controller initialization and pulse examples use a different reference from the current backend, and some published pulse endpoints lie outside the URDF angle range when converted naïvely. No affine mesh stretch or unverified 700-based conversion is applied.

The product keeps `visualGripperMappingEnabled=false`. The -1.4/0 rad range appears only in explicitly marked candidate geometry tests/render artifacts and is not a factory mapping. Joint/TCP pose can be reported while jaw appearance remains unresolved; those gripper meshes are marked separately rather than presented as verified live jaw feedback.

## Reproduce the local geometry audit

```bash
python3 tools/inspect_armpi_mount.py \
  --fpv-base-stl .local/robot_assets/source/arm/armpi_fpv_descrption/meshes/base_link.STL \
  --chassis-body-obj "My project/Assets/PuppyPi/ArmPi/Models/Generated/Chassis/Body.obj" \
  --output docs/armpi/mount_geometry_evidence.json
```

The audit reads geometry only and does not contact a robot or alter source assets. Numerical results are reproducible CAD evidence. Physical alignment, particular hardware revision, servo calibration, and safe operating limits remain separate validation tasks.

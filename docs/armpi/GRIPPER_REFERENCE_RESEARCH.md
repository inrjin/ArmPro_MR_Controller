# Gripper manufacturer reference research

Research date: **2026-11-05**. Evidence and derived arithmetic are also recorded in [gripper_reference_evidence.json](gripper_reference_evidence.json). This investigation changes no servo endpoints or production visual mapping.

## Confirmed physical reference

The manufacturer's **ArmPi FPV dimensional drawing labels the inner jaw opening as 55 mm** and the outer jaw width as 96 mm. This is the actual FPV drawing, not a specification borrowed from a generic gripper accessory. [Official product page](https://www.hiwonder.com/products/armpi-fpv), [original dimensional drawing](https://cdn.shopify.com/s/files/1/0084/2799/5187/files/11.3_6a8c0dc3-03ec-4739-a7a0-ee610571c619.jpg?v=1699266103).

The current Pro introduction identifies the FPV arm and removable mecanum chassis as the constituent assemblies. That establishes the relevance of the FPV geometry, but does not establish the servo calibration or firmware revision of this particular robot. The latest introduction describes Raspberry Pi 5; the pinned public ROS1 source below and the custom ROS2 backend are separate software references. [Official Pro introduction and packing list](https://docs.hiwonder.com/projects/ArmPi_Pro/en/latest/docs/1_read_before_studying.html).

## Manufacturer pulse examples

The official Pro ROS/OpenCV tutorial commands servo **ID 1** with different values for different tasks:

| Example | Open/release | Close/grasp |
|---|---:|---:|
| Face recognition, section 8.6 | 200 | 500 |
| Intelligent picking, section 8.8 | 120 | 450 |
| Intelligent transport, section 8.9 | 120 initially; 150 on release | Task dependent |

These are application examples using ROS1 `rospy`, not a published mechanical end-stop or pulse-to-gap calibration table. In the pinned official FPV sorting example, pre-grasp is 200 and grasp is 560. Neither source establishes that pulse 75 corresponds to the nominal 55 mm opening. [Official Pro tutorial](https://docs.hiwonder.com/projects/ArmPi_Pro/en/latest/docs/14_ros_opencv.html), [official FPV sorting source](https://github.com/Hiwonder/ArmPi-FPV/blob/5ab5b48bd79ab9ef58ac5fb388dd551cce493eed/src/object_sorting/scripts/sorting.py#L480).

## Angle-reference mismatch

The pinned official FPV controller configuration sets `r_joint`, servo ID 1, to **init 700**, with raw range 0–1000. Its controller uses 240° per 1000 units and computes the non-flipped joint angle relative to that init value. The backend instead centers its reported joint angle at **500**, with the same nominal scale. [Official controller configuration](https://github.com/Hiwonder/ArmPi-FPV/blob/5ab5b48bd79ab9ef58ac5fb388dd551cce493eed/src/hiwonder_servo_controllers/config/hiwonder_servo_controller.yaml#L57), [controller scale](https://github.com/Hiwonder/ArmPi-FPV/blob/5ab5b48bd79ab9ef58ac5fb388dd551cce493eed/src/hiwonder_servo_controllers/src/hiwonder_servo_controllers/joint_position_controller.py), [raw-angle conversion](https://github.com/Hiwonder/ArmPi-FPV/blob/5ab5b48bd79ab9ef58ac5fb388dd551cce493eed/src/hiwonder_servo_controllers/src/hiwonder_servo_controllers/joint_controller.py#L55), [backend conversion](https://github.com/Ksyear/ArmPro_Cpp_ROS2/blob/942a6feddd10eeabee421048f3e411d14b81d9a4/ros2_ws/src/armpi_hardware/src/conversions.cpp#L84).

The following is **derived reference arithmetic**, not a validated jaw pose:

```text
backend_r ≈ (pulse - 500) × π / 750
official_controller_q ≈ (pulse - 700) × π / 750
official_controller_q ≈ backend_r - 0.837758040957 radians
```

The original URDF limits `r_joint` to approximately ±90° (`±1.57` rad), while the documented open pulse 200 converts to approximately **−120°** under the official controller formula. Pulse 120 converts to −139.2°. The official joint-state publisher forwards controller angles without resolving this URDF mismatch. Therefore substituting the 700-based angle into the mesh is insufficient to establish a correct physical jaw pose. [Original URDF](https://github.com/Hiwonder/ArmPi-FPV/blob/5ab5b48bd79ab9ef58ac5fb388dd551cce493eed/src/armpi_fpv_descrption/urdf/armpi_fpv.urdf#L495), [joint-state publisher](https://github.com/Hiwonder/ArmPi-FPV/blob/5ab5b48bd79ab9ef58ac5fb388dd551cce493eed/src/hiwonder_servo_controllers/scripts/joint_state_publisher.py).

## Implementation boundary

The custom backend's configured open/close values remain **75/450**. Its normalized command is a software fraction over those endpoints; it is not a measured aperture fraction. The manufacturer sources checked here do not establish a pulse-to-gap curve, the physical meaning of URDF zero, equivalence across Pro/FPV hardware revisions, or the calibration of the user's machine. [Backend configuration](https://github.com/Ksyear/ArmPro_Cpp_ROS2/blob/942a6feddd10eeabee421048f3e411d14b81d9a4/ros2_ws/src/armpi_bringup/config/armpi.yaml#L126).

Keep `visualGripperMappingEnabled=false`. Do not promote the earlier candidate `[-1.4, 0]` mesh angle range to a manufacturer calibration, stretch the meshes to force a 55 mm opening, or assume a linear pulse→millimetre relationship. The public Pro materials inspected provide order-gated source access rather than a downloadable authoritative calibration package; no access restriction was bypassed. These unknowns remain explicitly unconfirmed, rather than being replaced by guessed measurements. See [physical assembly evidence](PHYSICAL_ASSEMBLY_REFERENCE.md) for the independently confirmed complete FPV base configuration.

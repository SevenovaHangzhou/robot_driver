# RT-Control machine configuration

KKOZIA-5 / SPEC v1.1 M0b data-only package skeleton.

- `devices/`: sourced model properties; unknown facts must remain `TBD`.
- `machines/Alfa_V3/`: machine wiring, manifest and explicit policies. `manifest.yaml` and
  `controllers.yaml` may list `parts` (`manifest/`, `controllers/`) that split one mapping; integ_composer
  merges them (`read_with_parts`) and validates the merged document, and an entry may appear only once.
- `units/Alfa_V3-01/`: installation and calibration for the placeholder unit.
- `evidence/`: read-only observations, never a composer or renderer input.

The directory name `Alfa_V3-01` is a placeholder approved by the SPEC; it is
not a confirmed serial number. No hardware values or production policies are
provided by this skeleton. Hardware-configuration owners populate these
assets after A0. Only share assets are installed; there is no code API.

Schemas are owned by `integ_composer` and the relevant protocol packages.

## Undeployed chassis trajectory candidate

For the full machine select physical profile `advantech_full` and control scope
`advantech_full_trajectory` explicitly, both at composition and at launch. The
physical profile is not named after this scope. The scope replaces only the
inactive base motion writer, retaining the arm, lift, wrist, head and peripheral
bindings. The original `advantech_full` scope remains the velocity selection.
The trajectory candidate starts with clock confirmation false. Its presence
is not permission to switch the running system or enable motion.


The explicit `chassis_trajectory` physical profile and control scope select N-08
`/rt/base/trajectory/command` and R-OUT-33 `/rt/base/trajectory/state` instead of Twist.
The target unit is `Alfa_V3-Advantech-01`; its existing calibration and geometry are
bound by the composer, not copied into the trajectory policy. Generate an offline
candidate with the installed packages:

```bash
ros2 run integ_composer compose_artifact --output /abs/candidate/chassis-trajectory \
  --robot-variant Alfa_V3 --machine-unit Alfa_V3-Advantech-01 \
  --physical-profile chassis_trajectory --control-scope chassis_trajectory --real
```

The controller artifact is `controllers.yaml`. After separate hardware authorization,
the existing startup entry selects it with:

```bash
rt_control_start --scope chassis_trajectory \
  generated_dir:=/abs/candidate/chassis-trajectory \
  robot_variant:=Alfa_V3 machine_unit:=Alfa_V3-Advantech-01 use_mock_hardware:=false
```

the physical profile defaults to the scope name. Generation is not deployment or
permission to start hardware.
`chassis_only` and `advantech_full` retain their velocity defaults.
The candidate keeps the base VELOCITY_READY path (steering CSP / drive CSV), with
one swerve writer, and retains `base_wheel_jtc` as the separate existing FJT mode
owner. Swerve trajectory mode is not FJT_READY and does not activate both writers.

This is not a hardware capability certification. `trajectory_clock_synchronized`
defaults to **false**, so trajectory replacement remains closed. Before an authorized
operation, verify the shared clock synchronization and drift, unit zero/geometry calibration,
and steering stop tracking (270 deg/s² / 900 deg/s³ are candidate limits). Only after
that verification may the operator explicitly set the clock confirmation in the
selected policy, regenerate the artifact, and configure/re-activate the controller.
Neither selecting the profile nor same-host placement automatically confirms clocks.
Do not edit a live artifact or treat an active controller parameter change as confirmation.

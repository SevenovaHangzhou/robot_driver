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

The offline full-machine candidate uses `advantech_full` for both the physical profile
and control scope. The enable manager owns one `whole_body` group. Its motion writer
starts inactive, claims the 15 upper-body CSP axes, four steering CSP axes and four drive
CSV axes on activation, and releases them on deactivation. The head remains a companion.
Clock confirmation defaults to false. The candidate still needs cross-domain migration,
matching release revisions, and machine validation before deployment.

The explicit `chassis_trajectory` physical profile and control scope select N-08
`/rt/rolling/base/command` and R-OUT-33 `/rt/rolling/base/state` instead of Twist.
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
`chassis_only` retains its velocity default.
The isolated `chassis_trajectory` scope keeps the base VELOCITY_READY path (steering CSP / drive CSV), with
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

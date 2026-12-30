# RT-Control interface boundary

`rt_control_interfaces` is private to this domain. It contains only RT-Control
internal messages such as `PlcIoState`; other
domains must not depend on it.

Cross-domain packages are not mirrored here. `deps.repos` vendors the
authoritative `robot_interfaces` repository at `src/vendor/robot_interfaces`,
including `robot_rt_control_interfaces`, `robot_system_interfaces`, and
`robot_interfaces_qos`. `source-lock.yaml` records the same immutable identity
for repository gates and release evidence. Change the upstream contract first,
then update the pin and all producers/consumers in one coordinated release.

The pin identifies releases and CI. Field integration may build a shared, possibly uncommitted
working tree instead (`RT_CONTROL_SHARED_INTERFACES`, see `tools/README.md`).

The public FJT and trajectory stream use the `v3_dual_arm_updown` set from
`contract/endpoints.yaml`. Consumers include `updown` in metres and both arms
in radians, and identify each axis by name. Rolling uses the same 15 axes as
fixed arrays in that order. See the commit pinned in `source-lock.yaml` for both contracts.

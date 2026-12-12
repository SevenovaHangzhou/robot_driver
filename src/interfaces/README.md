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

The public FJT and trajectory stream use the `v3_dual_arm_updown` set from
`contract/endpoints.yaml`. Consumers include `updown` in metres and both arms
in radians, and identify each axis by name. Rolling uses the same 15 axes as
fixed arrays in that order. See the commit pinned in `source-lock.yaml` for both contracts.

Rolling 输入点序列候选取消固定点数上限，保留15轴及 STOP_POSITION_GUARD 契约；
依赖接口 PR #35，Motion/RT-Control/客户端须统一SHA重编和同批升级。

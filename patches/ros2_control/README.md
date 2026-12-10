# ros2_control patches

Vendored at Humble 2.54.2 (`deps.repos`), the release installed on the Advantech IPC. Listed explicitly,
in order, by `tools/bootstrap_native_dev.sh` and `docker/rt-control/Dockerfile`. Numbers are never reused.

- `0001-cached-lifecycle-id`: Humble port of ros-controls/ros2_control#2884. Controllers and hardware
  component wrappers cache the lifecycle id so the real-time loop never constructs, destroys or reads
  `rclcpp_lifecycle::State`, which takes a process-wide lock in Humble rclcpp_lifecycle
  (ELECTRI-266, `platform-20261208-01`). Adds a member to `ControllerInterfaceBase`: every controller
  plugin must be built in the same workspace. Hardware plugin base classes keep their layout.

Drop this vendor when the installed Humble ros2_control release contains an equivalent fix.

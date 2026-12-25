"""Generic scope runtime: artifact, bus locks, owner preflight, staged hardware, controllers."""

from pathlib import Path
import uuid

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

from integ_bringup.scope_lifecycle import acquire_bus_locks
from integ_composer.artifact import load_artifact, runtime_arguments
from integ_composer.compose import preflight
from integ_composer.self_check import SelfCheckFailed
from integ_diagnostics.report import write_self_check

# Lock files stay open for the lifetime of this launch process.
_HELD_LOCKS = []


def _boolean(context, name):
    value = LaunchConfiguration(name).perform(context)
    if value not in {"true", "false"}:
        raise ValueError(f"{name} must be true or false")
    return value == "true"


def _optional_boolean(context, name, default):
    value = context.launch_configurations.get(name) or default
    if value not in {"true", "false"}:
        raise ValueError(f"{name} must be true or false")
    return value == "true"


def _then(next_actions, reason):
    def handler(event, _context):
        if event.returncode:
            return [EmitEvent(event=Shutdown(reason=reason))]
        return list(next_actions)

    return handler


def setup(context):
    use_mock_hardware = _boolean(context, "use_mock_hardware")
    scope = LaunchConfiguration("control_scope").perform(context)
    profile = LaunchConfiguration("physical_profile").perform(context) or scope
    build = load_artifact(
        LaunchConfiguration("generated_dir").perform(context),
        robot_variant=LaunchConfiguration("robot_variant").perform(context),
        machine_unit=LaunchConfiguration("machine_unit").perform(context),
        physical_profile=profile,
        control_scope=scope,
        use_mock_hardware=use_mock_hardware,
        jtc_only=_optional_boolean(context, "jtc_only", "false"),
        gravity_feedforward=_optional_boolean(context, "gravity_feedforward", "false"),
        sync_mode=context.launch_configurations.get("sync_mode", ""),
        speed_profile=context.launch_configurations.get("speed_profile", ""),
    )
    if not build.staged_hardware_activation:
        raise ValueError(f"scope {scope} does not declare staged_hardware_activation")
    if not use_mock_hardware:
        # Bus ownership first, then read-only owner checks, before any Node exists.
        _HELD_LOCKS.extend(acquire_bus_locks(build.lifecycle["bus_locks"]))
    generated_dir = LaunchConfiguration("generated_dir").perform(context)
    try:
        entries = preflight(build)
        write_self_check(scope, generated_dir, entries)
    except SelfCheckFailed as failure:
        write_self_check(scope, generated_dir, failure.entries)
        raise
    publish_robot_state = _optional_boolean(
        context,
        "publish_robot_state",
        "true" if build.lifecycle.get("publish_robot_state", False) else "false",
    )
    runtime = Path(build.runtime_dir)
    order = build.controller_order
    manager = Node(
        package="integ_bringup",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": build.robot_description},
            str(runtime / "controllers.yaml"),
        ],
        # Per-start values the scope declares; unrequested keys are ignored.
        arguments=runtime_arguments(build, {"startup_id": f"{scope}-{uuid.uuid4()}"}),
        output="both",
    )
    hardware = Node(
        package="integ_bringup",
        executable="scope_hardware_start",
        arguments=[str(runtime)],
        output="both",
    )
    lifecycle = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[*order["active"], "--controller-manager-timeout", "120"],
        output="both",
    )
    # Published only once the stack is loaded: presence means the scope runtime is up.
    capabilities = Node(
        package="integ_bringup",
        executable="scope_capabilities",
        arguments=[str(runtime)],
        output="both",
    )
    # Optional Runtime-LOG recorder: own spawner, started after the lifecycle controllers; its
    # exit (including a missing plugin) is not watched, so it can never stop the scope.
    recorder_names = build.lifecycle.get("recorder_controllers", [])
    after_lifecycle = [capabilities]
    # ELECTRI-254: a declared startup code the machine marks for automatic reset (drive
    # wheels 0x7122) is cleared once through /rt/reset_fault after the controllers are active.
    # The helper only reports; its exit is not watched, so it can never stop the scope.
    if any(entry.get("auto_reset") for entry in entries):
        after_lifecycle.append(
            Node(
                package="integ_bringup",
                executable="scope_startup_reset",
                output="both",
            )
        )
    if recorder_names:
        after_lifecycle.append(
            Node(
                package="controller_manager",
                executable="spawner",
                exec_name="runtime_log_recorder_spawner",
                arguments=[*recorder_names, "--controller-manager-timeout", "30"],
                output="both",
            )
        )
    # An enable-only scope has no motion controllers; the spawner needs at least one name.
    staged = []
    after_hardware = lifecycle
    if order["inactive"]:
        motion = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[*order["inactive"], "--inactive", "--controller-manager-timeout", "120"],
            output="both",
        )
        staged.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=motion, on_exit=_then([lifecycle], "motion load failed")
                )
            )
        )
        after_hardware = motion
    robot_state = (
        [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": build.robot_description}],
                output="both",
            )
        ]
        if publish_robot_state
        else []
    )
    # Diagnostics only reports; its exit is not watched, so it can never stop the scope.
    diagnostics = (
        [
            Node(
                package="integ_diagnostics",
                executable="integ_diagnostics",
                parameters=[{"generated_dir": generated_dir, "control_scope": scope}],
                output="both",
            )
        ]
        if (runtime / "diagnostics.yaml").is_file()
        else []
    )
    # R-IN-16 head action, present when the scope declares the head_move capability.
    head_move = (
        [
            Node(
                package="integ_head_move",
                executable="integ_head_move",
                parameters=[{"generated_dir": generated_dir}],
                output="both",
            )
        ]
        if any(item["name"] == "head_move" for item in build.lifecycle.get("capabilities", []))
        else []
    )
    # Unit peripheral nodes (chassis IMU): their exit is not watched and an offline device only
    # reports through its own status, so they can never stop the scope.
    peripherals = [
        Node(
            package=item["package"],
            executable=item["executable"],
            name=item["name"],
            parameters=[str(runtime / item["config_file"])],
            output="both",
        )
        for item in build.lifecycle.get("optional_peripherals", [])
    ]
    return [
        *robot_state,
        *diagnostics,
        *head_move,
        *peripherals,
        RegisterEventHandler(
            OnProcessExit(
                target_action=manager,
                on_exit=[EmitEvent(event=Shutdown(reason=f"{scope} controller manager exited"))],
            )
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=hardware,
                on_exit=_then([after_hardware], "hardware activation failed"),
            )
        ),
        *staged,
        RegisterEventHandler(
            OnProcessExit(
                target_action=lifecycle,
                on_exit=_then(after_lifecycle, "lifecycle load failed"),
            )
        ),
        manager,
        hardware,
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_mock_hardware", default_value="true"),
            DeclareLaunchArgument("control_scope", default_value="chassis_only"),
            DeclareLaunchArgument("physical_profile", default_value=""),
            DeclareLaunchArgument("jtc_only", default_value="false"),
            DeclareLaunchArgument(
                "gravity_feedforward", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "sync_mode", default_value="", description="EtherCAT force bench: sm or dc"
            ),
            DeclareLaunchArgument(
                "speed_profile", default_value="", description="Must match the composed speed profile"
            ),
            DeclareLaunchArgument(
                "publish_robot_state",
                default_value="",
                description="true/false overrides the scope's publish_robot_state",
            ),
            DeclareLaunchArgument(
                "robot_variant", description="required; must match the artifact selection"
            ),
            DeclareLaunchArgument(
                "machine_unit", description="required; must match the artifact selection"
            ),
            DeclareLaunchArgument(
                "generated_dir",
                default_value=EnvironmentVariable("RT_CONTROL_GENERATED_DIR", default_value=""),
                description="Absolute artifact directory from compose_artifact",
            ),
            OpaqueFunction(function=setup),
        ]
    )

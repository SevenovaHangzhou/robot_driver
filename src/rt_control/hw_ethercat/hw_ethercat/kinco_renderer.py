"""Kinco cyclic fragments; real facts and explicit fixture values remain separate."""

from copy import deepcopy
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from infra_renderer import calibration_id, xml_param
import yaml

from .profiles import master_parameters, pdo_objects

COMMANDS = (
    "position",
    "velocity",
    "mode_of_operation",
    "control_word",
    "write_sequence",
    "write_mask",
)
STATES = (
    "position",
    "velocity",
    "mode_of_operation_display",
    "status_word",
    "feedback_age_ms",
    "mode_switch_ready",
    "mode_request_ack",
    "command_fresh",
    "mode_request_error",
    "feedback_sequence",
    "sent_sequence",
    "feedback_sequence_at_send",
    "sent_velocity",
    "error_word_1",
    "error_word_2",
)


PID_STATES = (
    "current_actual_raw",
    "torque_actual_raw",
    "dc_link_voltage_raw",
    "internal_limit_active",
    "sent_position",
)


def conversion_factors(counts, ratio, sign, velocity_dec):
    position = sign * counts * ratio / (2.0 * math.pi)
    velocity = (
        sign
        * counts
        * ratio
        * 60
        * velocity_dec["numerator"]
        / (2.0 * math.pi * velocity_dec["denominator"])
    )
    return position, velocity


def missing_facts(request, profile):
    machine, unit = request["machine"], request["unit"]
    spec = machine["spec"]
    fields = {
        "machine.verified": machine["verified"],
        "unit.verified": None if unit is None else unit["verified"],
        "deployment.ethercat.master_id": request["deployment"]["ethercat"]["master_id"],
    }
    fields.update({"profile.identity." + key: value for key, value in profile["identity"].items()})
    for key, value in profile["adapter"].items():
        if isinstance(value, dict):
            fields.update({f"profile.adapter.{key}.{role}": item for role, item in value.items()})
        else:
            fields["profile.adapter." + key] = value
    fields.update(
        {
            "profile." + key: profile[key]
            for key in ("dc_cycle_ns", "assign_activate", "pdo_watchdog_ms")
        }
    )
    assembly = request["devices"][spec["assembly"]]
    for role in ("steering", "drive"):
        fields.update(
            {f"assembly.{role}.{key}": value for key, value in assembly["spec"][role].items()}
        )
    for axis in spec["axes"]:
        label = f"{axis['module_position']}.{axis['role']}"
        for key in ("ring_position", "robot_model_joint", "direction"):
            fields[label + "." + key] = axis[key]
        fields[label + ".motor_encoder_counts_per_revolution"] = request["devices"][axis["device"]][
            "motor_encoder_counts_per_revolution"
        ]
    if unit is not None:
        for module in unit["spec"]["modules"]:
            for key in (
                "effective_wheel_radius_m",
                "module_x_m",
                "module_y_m",
                "steering_zero_counts",
                "drive_zero_counts",
            ):
                fields[module["module_position"] + "." + key] = module[key]
    return [
        path for path, value in fields.items() if value is None or value is False or value == "TBD"
    ]


def render(request, share, validate_module, validate_unit, validate_device):
    machine = validate_module(request["module"], request["machine"])
    unit = validate_unit(request["module"], request["unit"])
    spec = machine["spec"]
    profile = yaml.safe_load((share / "config/profiles" / (spec["profile"] + ".yaml")).read_text())
    pid_feedback = spec.get("pid_feedback", False)
    mock = request["use_mock_hardware"]
    missing = missing_facts(request, profile)
    if not mock and missing:
        raise ValueError("Missing real chassis facts: " + ", ".join(missing))
    calibrations = {module["module_position"]: module for module in unit["spec"]["modules"]}
    if len(calibrations) != len(unit["spec"]["modules"]):
        raise ValueError("Duplicate chassis calibration module_position")
    for calibration in calibrations.values():
        radius = calibration["effective_wheel_radius_m"]
        if radius != "TBD" and (not math.isfinite(radius) or radius <= 0):
            raise ValueError("Effective wheel radius must be positive and finite")
    exports = {"steering_joints": {}, "drive_joints": {}, "steering_to_yaw_sign": {}}
    # Joint position range each drive accepts (its adapter limits), per role and module position;
    # drives whose CSP/CSV mode follows the controller set (mode_switching).
    for role in ("steering", "drive"):
        exports[role + "_position_min"] = {}
        exports[role + "_position_max"] = {}
    exports["mode_switching_joints"] = []
    # The controller refuses to configure unless the chassis data and the unit
    # calibration are both verified; this is the single source of that flag.
    exports["calibration_verified"] = machine["verified"] is True and unit["verified"] is True
    # Identity of every wiring, conversion, zero and geometry fact rendered here.
    exports["calibration_id"] = calibration_id(
        machine["module"],
        spec,
        unit["spec"],
        profile if pid_feedback else {k: v for k, v in profile.items() if k != "pid_feedback"},
        *(request["devices"][reference] for reference in request["module"]["device_refs"]),
    )
    for target, source in (
        ("wheel_radius", "effective_wheel_radius_m"),
        ("module_x", "module_x_m"),
        ("module_y", "module_y_m"),
    ):
        exports[target] = {key: item[source] for key, item in calibrations.items()}
    assembly = request["devices"][spec["assembly"]]
    families = yaml.safe_load((share / "config/profiles/families.yaml").read_text())["families"]
    for reference in request["module"]["device_refs"]:
        if request["devices"][reference]["family"] not in families:
            raise ValueError(f"Unsupported device family: {reference}")
    known_positions = all(type(axis["ring_position"]) is int for axis in spec["axes"])
    axes = (
        sorted(spec["axes"], key=lambda axis: axis["ring_position"])
        if known_positions
        else spec["axes"]
    )
    if len(axes) != request["module"]["actuator_count"]:
        raise ValueError("Axis count differs from declared module")
    joints, managed, runtime_files, responders, diagnostic_devices = [], [], {}, [], []
    master_id = request["deployment"]["ethercat"]["master_id"]
    preflight_axes, pdo_checks, position_windows = [], [], []
    groups = {group["name"]: [] for group in request["module"]["mode_groups"]}
    for axis in axes:
        device = request["devices"][axis["device"]]
        family = families[device["family"]]
        if (
            axis["mode_of_operation"] not in family["certified_modes"]
            or axis["interface_contract"] not in family["interface_contracts"]
        ):
            raise ValueError("Unsupported Kinco mode/interface contract")
        name = (
            axis["mock_joint_name"]
            if mock and axis["robot_model_joint"] == "TBD"
            else axis["robot_model_joint"]
        )
        exported = exports[axis["role"] + "_joints"]
        if axis["module_position"] in exported:
            raise ValueError("Duplicate chassis axis role/module_position")
        exported[axis["module_position"]] = name
        if axis["role"] == "steering":
            # Robot-model q to chassis heading; a model fact, not controller policy.
            # ROS declares the controller parameter as a double array.
            sign = axis.get("model_heading_sign", "TBD")
            exports["steering_to_yaw_sign"][axis["module_position"]] = (
                sign if sign == "TBD" else float(sign)
            )
        diagnostic_devices.append(
            {
                "name": name,
                "role": "drive",
                "device": axis["device"],
                "address": {"master_id": master_id, "ring_position": axis["ring_position"]},
                "state": {
                    "al_state": f"ethercat_slave_{axis['ring_position']}/al_state",
                    "status_word": f"{name}/status_word",
                    # 0x2601/0x2602, decoded per bit with the device fault table.
                    "error_word_1": f"{name}/error_word_1",
                    "error_word_2": f"{name}/error_word_2",
                },
            }
        )
        joint = ET.Element("joint", name=name)
        for interface in COMMANDS:
            element = ET.SubElement(joint, "command_interface", name=interface)
            # Motion targets start as "no producer" (NaN); 0 would be a real target.
            initial = (
                axis["mode_of_operation"]
                if interface == "mode_of_operation"
                else "nan"
                if interface in ("position", "velocity")
                else 0
            )
            xml_param(element, "initial_value", initial)
        # User 2026-11-28: steering omits torque after repeated mapping timeouts.
        pid_torque = axis["role"] == "drive"
        pid_states = tuple(s for s in PID_STATES if s != "torque_actual_raw" or pid_torque)
        for interface in STATES + (pid_states if pid_feedback else ()):
            element = ET.SubElement(joint, "state_interface", name=interface)
            # GenericSystem defaults non-standard states to NaN but rejects
            # the literal "nan" in an explicit initial_value.
            if mock and interface not in PID_STATES:
                xml_param(
                    element,
                    "initial_value",
                    64
                    if interface == "status_word"
                    else axis["mode_of_operation"]
                    if interface == "mode_of_operation_display"
                    else 0,
                )
        config = deepcopy(profile["driver_config"])
        if mock:
            config.update(
                vendor_id=profile["mock_identity"]["vendor_id"],
                product_id=profile["mock_identity"]["product_code"],
                assign_activate=profile["mock_identity"]["assign_activate"],
            )
            adapter = deepcopy(profile["mock_adapter"])
        else:
            role = axis["role"]
            ratio = assembly[
                "steering_motor_turns_per_axis_turn"
                if role == "steering"
                else "drive_motor_turns_per_wheel_turn"
            ]
            factors = conversion_factors(
                device["motor_encoder_counts_per_revolution"],
                ratio,
                axis["direction"],
                profile["velocity_dec"],
            )
            calibration = calibrations[axis["module_position"]]
            bounds = assembly["spec"][role]
            minimum = (
                bounds["software_min_angle_rad"]
                if role == "steering"
                else bounds["min_position_rad"]
            )
            maximum = (
                bounds["software_max_angle_rad"]
                if role == "steering"
                else bounds["max_position_rad"]
            )
            adapter = {
                "verified": True,
                "mock_only": False,
                "position_counts_per_unit": factors[0],
                "velocity_counts_per_unit": factors[1],
                "position_offset_counts": calibration[
                    "steering_zero_counts" if role == "steering" else "drive_zero_counts"
                ],
                "min_position": minimum,
                "max_position": maximum,
                "max_abs_velocity": bounds["max_abs_velocity_rad_s"],
                **{
                    key: value[role] if isinstance(value, dict) else value
                    for key, value in profile["adapter"].items()
                },
            }
            config.update(
                vendor_id=profile["identity"]["vendor_id"],
                product_id=profile["identity"]["product_code"],
                assign_activate=profile["assign_activate"],
            )
        config["kinco_cyclic_mode"] = adapter
        if pid_feedback:
            diagnostic_pdo = deepcopy(profile["pid_feedback"])
            if not pid_torque:
                diagnostic_pdo["channels"] = [
                    c for c in diagnostic_pdo["channels"] if c["index"] != 0x6077
                ]
            config["tpdo"].append(diagnostic_pdo)
            adapter["pid_feedback"] = True
            adapter["pid_torque_feedback"] = pid_torque
        for bound, key in (("min", "min_position"), ("max", "max_position")):
            exports[f"{axis['role']}_position_{bound}"][axis["module_position"]] = adapter[key]
        if axis.get("mode_switching", False):
            exports["mode_switching_joints"].append(name)
        relative = name + ".yaml"
        runtime_files[relative] = yaml.safe_dump(config, sort_keys=False)
        if not mock:
            for key, value in {
                "name": name + "_drive",
                "plugin": profile["driver_plugin"],
                "alias": 0,
                "position": axis["ring_position"],
                "mode_of_operation": axis["mode_of_operation"],
                "slave_config": str(Path(request["runtime_dir"]) / relative),
                **({"mode_switching": "true"} if axis.get("mode_switching", False) else {}),
            }.items():
                xml_param(joint, "ec_module." + key, value)
        joints.append(joint)
        managed.append(name)
        for group in request["module"]["mode_groups"]:
            if group["mode_of_operation"] == axis["mode_of_operation"]:
                groups[group["name"]].append(name)
        if type(axis["ring_position"]) is int:
            responders.append({"ring_position": axis["ring_position"], **profile["identity"]})
        if not mock:
            ring = axis["ring_position"]
            # Read-only admission: disabled and unfaulted, saved PDOs match, steering in range.
            # startup_reset_codes (ELECTRI-254): declared 0x603F codes the preflight admits and the
            # launcher clears once with the enable_manager fault reset after the stack is active.
            codes = sorted(int(code, 16) for code in axis.get("startup_reset_codes", []))
            preflight_axes.append(
                {
                    "ring_position": ring,
                    # Separate lists: a shared object would be dumped as a forbidden YAML alias.
                    "allowed_errors": list(codes),
                    "auto_reset_errors": list(codes),
                    "allow_shutdown_ready": True,
                }
            )
            pdo_checks.append({"ring_position": ring, "objects": pdo_objects(config)})
            if axis["role"] == "steering":
                ends = sorted(
                    adapter[key] * adapter["position_counts_per_unit"]
                    + adapter["position_offset_counts"]
                    for key in ("min_position", "max_position")
                )
                position_windows.append(
                    {"ring_position": ring, "raw_min": ends[0], "raw_max": ends[1]}
                )
    topology = {
        "master_id": master_id,
        "responders": responders,
        "axes": preflight_axes,
        "branches": [],
        "internal_ports": [],
        "kind": "cia402_topology",
        "ethercat_mac": None if mock else request["deployment"].get("host", {}).get("ethercat_mac"),
        "pdo_checks": pdo_checks,
        "position_windows": position_windows,
        "preflight_required": not mock,
    }
    from .master_health import (
        master_diagnostic,
        offline_exports,
        sensors as health_sensors,
    )

    exports.update(offline_exports(request, axes))
    # Every chassis joint in bus order, e.g. for a joint state broadcaster beside other modules.
    exports["joint_names"] = list(managed)

    params = {
        "master_id": topology["master_id"],
        "control_frequency": request["bus_cycle_hz"],
        **master_parameters(share),
    }
    if mock:
        params = {"calculate_dynamics": "false", **params}
    return {
        "hardware_system_id": machine["master_system"],
        "hardware_plugin": "mock_components/GenericSystem"
        if mock
        else "ethercat_driver/EthercatDriver",
        "hardware_params": params,
        "joints": joints,
        "sensors": health_sensors(request, axes),
        "managed_joints": managed,
        "parameter_exports": exports,
        "actuator_groups": groups,
        "resource_claims": [f"ring:{item['ring_position']}" for item in responders],
        "runtime_files": runtime_files,
        "expected_topology": topology,
        "diagnostic_devices": master_diagnostic(request, master_id) + diagnostic_devices,
    }

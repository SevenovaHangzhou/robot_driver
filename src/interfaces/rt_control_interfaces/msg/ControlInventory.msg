# Same-host RT-Control only. One successful pair of controller-manager requests.
# Timestamp is CLOCK_MONOTONIC at dispatch, not the time a cached reply was read.
uint64 requested_monotonic_ns
string producer_instance_id
string control_scope
# Only name/type/state and name/class_type/state respectively. No interface lists.
controller_manager_msgs/ControllerState[] controller
controller_manager_msgs/HardwareComponentState[] component

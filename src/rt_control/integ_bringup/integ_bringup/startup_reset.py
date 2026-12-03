"""One automatic fault reset after startup for declared startup codes (ELECTRI-254).

The launcher starts this only when the read-only preflight admitted a fault code that the machine
declares as `startup_reset_codes` (user 2026-12-02: drive-wheel 0x7122). It calls the public
/rt/reset_fault once enable_manager accepts it, reports the result and exits; it never enables,
never retries after a definite answer and never stops the scope.
"""

import time

SERVICE = "/rt/reset_fault"
# enable_manager answers that mean "not ready yet": try again until the deadline.
RETRY_STAGES = frozenset({"controller_inactive", "operation_in_progress", "device_offline"})


def reset_once(call, *, deadline_s=60.0, period_s=1.0, clock=time.monotonic, sleep=time.sleep):
    """call() -> (ok, stage) or None when the service is unavailable. Returns (ok, stage, tries)."""
    end = clock() + deadline_s
    tries = 0
    while True:
        answer = call()
        tries += 1
        if answer is not None:
            ok, stage = answer
            if ok or stage not in RETRY_STAGES:
                return ok, stage, tries
        if clock() + period_s > end:
            return False, "timeout" if answer is None else answer[1], tries
        sleep(period_s)


def main(argv=None):
    import rclpy
    from robot_rt_control_interfaces.srv import RtEnable

    rclpy.init()
    node = rclpy.create_node("rt_startup_fault_reset")
    client = node.create_client(RtEnable, SERVICE)
    log = node.get_logger()

    def call():
        if not client.wait_for_service(timeout_sec=1.0):
            return None
        future = client.call_async(RtEnable.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
        response = future.result()
        if response is None:
            return None
        log.info(
            f"startup fault reset: ok={response.ok} stage={response.stage} "
            f"joint={response.failed_joint or '-'} status=0x{response.status_word:04x}"
        )
        return response.ok, response.stage

    try:
        ok, stage, tries = reset_once(call)
        (log.info if ok else log.error)(
            f"STARTUP_FAULT_RESET ok={ok} stage={stage} attempts={tries}"
            + ("" if ok else "; drives stay faulted, power-cycle and check the drive")
        )
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0

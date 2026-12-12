# periph_bms

Golden Phoenix BMS CAN protocol V1.1 dual-battery monitor and opt-in discharge
coordinator. The node uses SocketCAN for a CAN card exposing a Linux `canX`
interface. It never configures the interface. Automatic control is disabled by default.

## CAN contract

- Physical bus: CAN, 250 kbit/s, configured by the host before the node starts.
- Transport: SocketCAN, with the target CAN card's `canX` selected by configuration.
- Frame type: 29-bit extended data frame, 8-byte payload.
- Poll plan: `0x90/0x91/0x92/0x93/0x94/0x95/0x98` for addresses `0x01` and `0x02`.
- Each address and data ID is queried once per 200 ms, staggered across the cycle.
- Response byte 0-1: accumulated voltage, scale 0.1 V.
- Response byte 6-7: SOC, scale 0.1 percent.

The PDF does not define multi-byte byte order. `multi_byte_order: auto` accepts a frame
only when the SOC range identifies one unique order, then locks that order for the
process lifetime. Set `big_endian` or `little_endian` explicitly after a captured frame
or vendor confirmation. Ambiguous auto-detection never updates the published sample.

## One replaceable pack per bus

Set `single_pack_per_bus: true` for a bus carrying one replaceable battery. Both configured
addresses are still polled, but only `battery_state_topic` and `battery_diagnostics_topic` are
published. The topic identifies the physical slot; `serial_number` retains the selected CAN
address (not a manufacturer serial number). Secondary topics are not published in this mode.

A fresh decoded total-status (0x90) frame establishes address presence. Exactly one responding
address is routed to the slot. Two addresses within `frame_timeout_s` produce an ERROR diagnostic,
`present=false`, empty address and NaN measurements; neither address is preferred. No response
produces STALE with the same invalid measurements. After replacement, an overlapping old address
must age out before the new one is adopted (at most the configured timeout plus one publication
period). Full status/MOS/fault freshness is still required by the existing measurement-validity
rules. Faulty batteries are reported, not hidden by selecting another address.

This mode requires `automatic_discharge_control: false`; combining them rejects startup. It does
not configure the CAN interface or change BMS addresses, and never sends MOS commands. The default
`false` retains the existing two-pack publication and control behavior.

## Configuration

The installed configuration is `share/periph_bms/config/bms_node.yaml`. The host must
first verify the CAN card is wired to the battery bus, identify its actual `canX`, and
configure that interface at 250 kbit/s. Set `can_interface` in both the package and
bringup configurations to that verified name. `expected_adapter_serial` is optional:
when nonempty it is checked before opening the CAN socket; leave it empty for a
non-USB CAN card. The node reconnects when the interface is absent or goes down.
`automatic_discharge_control=false` keeps the node read-only. Enabling control requires
valid join/trip voltage limits, current limit, cell voltage and temperature limits,
stable/observation and command/status timeouts, and the measured `0x93` MOS on/off
values in YAML. Invalid or missing values reject node startup. The shipped YAML uses
invalid placeholders and does not enable K2 or D9 writes.

The configured domain-private Bool topics are `/bms/k2/command` (true closes,
false opens), `/bms/k2/closed` (physical auxiliary-contact feedback),
`/bms/loads/stop_request` (true requests load stop), and `/bms/loads/stopped`
(actual load-stop feedback). Topic publication alone does not drive a physical relay.
The target CAN card is reported as `can0`; this is not the earlier USB-CAN adapter.
The user reports that both battery addresses answer `0x90` queries and that manual
parallel discharge works. This does not validate automatic K2 switching or fault
isolation. The K2 hardware adapter is not in this package or the current electrical drawing;
it must use a DC-rated contactor, provide actual contact feedback, default open,
and de-energize on command heartbeat loss or process death. The controller will not
join without fresh contact/load feedback and command subscribers. It sends `D9`
only in enabled mode, checks the D9 reply and subsequent `0x93`, then closes K2
after the stable voltage window. A fault requests load stop before low-current MOS
switching; a secondary fault also opens K2. This software path has no real-hardware
commissioning evidence and does not replace the independent protection chain.
If the other pack faults after the first isolation is latched, the controller
re-enters load-stop handling and requests isolation of that second pack as well.
There is currently no producer for the K2 auxiliary-contact or load-stop feedback
topics in this repository; a ROS subscriber by itself is not proof of a wired output.
S1 on `0x01` is a manual switch. On a primary fault the controller requests `D9=0`
for `0x01`; it cannot operate S1, and the IPC may immediately lose power if the
secondary pack is not already connected. On a secondary fault it requests `D9=0`
for `0x02` and opens K2 after load-stop/low-current checks. A command or topic
publication alone does not prove that either pack was isolated.

The four control topics must be pairwise distinct after ROS name expansion and
remapping. Subscriber counts remain a connectivity check, not a new execution-end
readiness handshake. CAN reconnect waits do not suspend control ticks or relay-hold
publication. D9 write failures do not directly reset the connection. Every D9 OFF
retry rechecks fresh load-stop and low-current feedback.

Before a command is sent, stale K2 or primary MOS feedback only pauses admission
and resets the stable window; fresh unexpected K2 closure still latches a fault.
After D9 has been sent, stale or unexpectedly closed K2 feedback aborts the handshake
with a latched fault. An unexpected primary MOS OFF during joining or
running enters `awaiting_primary_mos_isolation_policy`: request load stop and latch;
do not choose a K2 isolation or supply-transfer policy. This state returns early:
later secondary faults do not enter the normal second-pack isolation path. The
system owners must resolve this exception before enabling control.
Normal phase progress emits INFO, fault-handling progress WARN, and fault/policy
latches ERROR; unchanged phases do not log every control tick.

Automatic control remains prohibited until the system owners settle controlled
shutdown, K2 level/edge/debounce/heartbeat semantics, isolation after unexpected
primary MOS loss, and load-stop persistence after fault latching. K2 OFF retries
are not changed by this review fix. See ELECTRI-131 and BQ-152.

The primary `0x01` pack publishes `/rt/battery/left/state`; secondary `0x02` publishes
`/rt/battery/right/state`. They are not averaged or summed because diode ORing
does not guarantee current sharing. A missing or stale pack publishes `present=false`
with invalid numeric values. `temperature` carries the highest cell temperature and is
NaN when its frame is older than `frame_timeout_s`. `power_supply_health` is `OVERHEAT`
for a temperature-high alarm, `COLD` for a temperature-low alarm, `UNSPEC_FAILURE` for
any other `0x98` alarm or vendor fault code, `GOOD` when the pack is fresh without
alarms, and `UNKNOWN` while no `0x98` frame is available.

The vendor document defines no rule for when the BMS opens the charge or discharge MOS by
itself and does not say whether a first-level alarm cuts the load, so the reported switch
state is passed through instead of inferred: the diagnostics summary carries
`operating_state`, `charge_mos` and `discharge_mos` from `0x93`. The discharge controller
still requires a pack without any `0x98` alarm and inside the configured temperature window,
so publishing does not relax the discharge conditions.

Each pack also publishes `/rt/battery/{left,right}/diagnostics`
(`diagnostic_msgs/msg/DiagnosticArray`, same 5 s period as the state topics): one summary
row `<pack>` and one row per active `0x98` bit with `code`, `level` (`first`/`second`/
`fault`), `kind` and `bit` values, plus highest/lowest cell, MOS and board temperatures.
The vendor document names two warning levels without stating which is more severe;
`first` is treated as the less severe one. Wording for people belongs to the consumer,
not to the driver. None of this replaces the hardware safety chain.

See the dual Golden Phoenix power-flow record for the physical connection and charging
restrictions. Charging MOS is not controlled by this package.

## Build and test

`bms_protocol` and `bms_can_transport` expose ROS-independent headers under
`include/periph_bms/protocol/`. Include `periph_bms/protocol/protocol.hpp` or
`periph_bms/protocol/can_transport.hpp`; link the corresponding existing library target.
The discharge controller and ROS node remain outside the protocol directory.

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select periph_bms
colcon test --packages-select periph_bms
colcon test-result --verbose
```

The tests cover protocol decoding, both CAN addresses, the discharge state machine,
CAN frame filtering, fail-closed configuration, and node shutdown without a CAN device.

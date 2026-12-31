# RT-Control internal soft-stop state. Not a safety-rated stop acknowledgement.
uint8 NORMAL=0
# Latched; at least one motion group is not measured at rest.
uint8 STOPPING=1
# Latched; every motion group is measured at rest: release is possible.
uint8 HELD=2
builtin_interfaces/Time stamp
uint8 state
uint64 generation
# Motion groups covered by the soft stop, and those not at rest yet as "<group>: <why>".
string[] groups
string[] waiting

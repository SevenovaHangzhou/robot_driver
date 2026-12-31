# RT-Control internal soft-stop state. Not a safety-rated stop acknowledgement.
uint8 NORMAL=0
# Latched, braking or waiting for the confirmation.
uint8 STOPPING=1
# Every motion group holds and its joints are measured at rest: release is possible.
uint8 HELD=2
# Latched, but not confirmed in time or the confirmation was lost. Release is refused.
uint8 UNCONFIRMED=3
builtin_interfaces/Time stamp
uint8 state
uint64 generation
# Motion groups covered by the soft stop, and those not confirmed yet as "<group>: <why>".
string[] groups
string[] waiting

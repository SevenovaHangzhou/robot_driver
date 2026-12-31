# RT-Control internal soft-stop latch, enable_manager -> motion controllers. Not a safety function.
# Increments on every latch and every release.
uint64 generation
# True: brake within the controller's own limits, hold with the drives enabled, reject commands.
bool latched

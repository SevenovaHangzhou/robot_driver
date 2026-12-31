# RT-Control internal progress report, published by a running motion controller while latched.
# Controller name; enable_manager matches it with the group's active controller.
string controller
# SoftStopCommand.generation this report answers.
uint64 generation
# The realtime loop has seen this generation, finished braking and commands zero velocity.
# Not a measurement: enable_manager confirms the standstill from the joint positions.
bool held

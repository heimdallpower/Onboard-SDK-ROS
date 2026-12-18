# On-demand M600 telemetry (dji_sdk/set_extra_telemetry). Raw FC values, 1:1 with the
# OSDK struct, no frame or unit conversion. [M] = measured, meaning uncertain; [I] = inferred.
std_msgs/Header header
float32 x                     # local position, 0 at origin [M]
float32 y
float32 z
float32 r0
float32 r1

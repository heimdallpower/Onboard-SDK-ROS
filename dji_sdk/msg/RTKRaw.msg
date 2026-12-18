# On-demand M600 telemetry (dji_sdk/set_extra_telemetry). Raw FC values, 1:1 with the
# OSDK struct, no frame or unit conversion. [M] = measured, meaning uncertain; [I] = inferred.
std_msgs/Header header
# Layout unknown [I]
uint8[80] bytes

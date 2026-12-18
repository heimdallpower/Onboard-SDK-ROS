# On-demand M600 telemetry (dji_sdk/set_extra_telemetry). Raw FC values, 1:1 with the
# OSDK struct, no frame or unit conversion. [M] = measured, meaning uncertain; [I] = inferred.
std_msgs/Header header
# Layout inferred, unverified on hardware [I]
geometry_msgs/Vector3 gyro
geometry_msgs/Vector3 acc
float32 aux0
float32 aux1
float32 aux2

# On-demand M600 telemetry (dji_sdk/set_extra_telemetry). Raw FC values, 1:1 with the
# OSDK struct, no frame or unit conversion. [M] = measured, meaning uncertain; [I] = inferred.
std_msgs/Header header
float32 q0                    # FC attitude quaternion w,x,y,z (level = 1,0,0,0)
float32 q1
float32 q2
float32 q3
geometry_msgs/Vector3 rate    # body angular rate, rad/s [M]
float32 reserved0             # reads 0 [M]
float32 reserved1             # reads 0 [M]
float32 aux                   # unidentified [M]
uint16 counter0               # one of the counters increments [M]
uint16 counter1
uint16 counter2

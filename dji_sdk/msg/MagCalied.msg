# On-demand M600 telemetry (dji_sdk/set_extra_telemetry). Raw FC values, 1:1 with the
# OSDK struct, no frame or unit conversion. [M] = measured, meaning uncertain; [I] = inferred.
std_msgs/Header header
int16 x                       # mag counts, axis order TBD [M]
int16 y
int16 z
int16 derived                 # magnitude/heading [M]
int16 cal0                    # constant scale/calibration [M]
int16 cal1

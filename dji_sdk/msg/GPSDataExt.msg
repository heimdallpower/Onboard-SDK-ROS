# On-demand M600 telemetry (dji_sdk/set_extra_telemetry). Raw FC values, 1:1 with the
# OSDK struct, no frame or unit conversion. [M] = measured, meaning uncertain; [I] = inferred.
std_msgs/Header header
uint32 date                   # yyyymmdd
uint32 time                   # hhmmss
int32 longitude               # 1e-7 deg
int32 latitude                # 1e-7 deg
int32 HFSL                    # height above MSL, mm
geometry_msgs/Vector3 velocity_ned  # cm/s [M]
float32[6] accuracy           # fixed config/covariance [M]
uint8[16] reserved

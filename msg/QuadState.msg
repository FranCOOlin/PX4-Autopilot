# QuadState.msg

uint64 timestamp            # [us] uORB发布时间 (hrt_absolute_time)

# 1) 位置 (NED, meters)
float32 px                  # [m]
float32 py                  # [m]
float32 pz                  # [m]

# 2) 线速度 (NED, m/s)
float32 vx                  # [m/s]
float32 vy                  # [m/s]
float32 vz                  # [m/s]

# 3) 姿态四元数 (w, x, y, z)
float32[4] q                # unit quaternion

# 4) 角速度 (body frame, rad/s)
float32[3] gyro_rad         # [rad/s] x y z

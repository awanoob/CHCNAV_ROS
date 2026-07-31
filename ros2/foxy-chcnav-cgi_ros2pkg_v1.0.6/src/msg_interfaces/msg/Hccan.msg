std_msgs/Header header

uint16 week                                     # gps 周 (time_id 帧)
float64 second                                  # gps 周内秒 (time_id 帧)

geometry_msgs/Vector3 raw_angular_velocity      # IMU 角速度原始值 xyz (deg/s) (angrate_rawIMU_id 帧)
geometry_msgs/Vector3 raw_acceleration          # IMU 加速度原始值 xyz (g) (accel_rawIMU_id 帧)

# 状态 (sys_status_id 帧)
# state_ins 组合状态
#           0-初始化
#           1-卫导模式
#           2-组合导航模式
#           3-纯惯导模式
# status_gnss GNSS状态 含义同 Hcinspvatzcb stat[1]
uint8 state_ins                                 # INS 组合状态
uint8 num_sats_used                             # 主天线使用卫星颗数
uint8 status_gnss                               # GNSS 状态
uint8 num_sats2_used                            # 辅天线使用卫星颗数
float32 age                                     # 差分龄期 s
uint8 num_sats                                  # 主天线可见卫星颗数
uint8 num_sats2                                 # 辅天线可见卫星颗数

float64 latitude                                # 纬度 (deg) (latitude_id 高精度帧)
float64 longitude                               # 经度 (deg) (longitude_id 高精度帧)
float64 latitude2                               # 纬度 (deg) (0x324 经纬度合并帧, 低精度)
float64 longitude2                              # 经度 (deg) (0x324 经纬度合并帧, 低精度)
float64 altitude                                # 海拔 (m) (altitude_id 帧)

float32[3] position_stdev                       # 位置西格玛 [0]e [1]n [2]u (m) (pos_sigma_id 帧)

geometry_msgs/Vector3 enu_velocity              # 大地坐标系速度 [x]e 东 [y]n 北 [z]u 天 (m/s) (velocity_level_id 帧)
float32 speed                                   # 合成速度 (m/s) (velocity_level_id 帧)
float32[3] enu_velocity_stdev                   # 大地坐标系速度西格玛 [0]e [1]n [2]u (m/s) (velocity_level_sigma_id 帧)
float32 speed_stdev                             # 合成速度西格玛 (m/s) (velocity_level_sigma_id 帧)

geometry_msgs/Vector3 vehicle_linear_acceleration   # 车辆坐标系加速度 xyz (g) (accel_vehicle_id 帧)
geometry_msgs/Vector3 vehicle_angular_velocity      # 车辆坐标系角速度 xyz (deg/s) (angrate_vehicle_id 帧)

float32 yaw                                     # 航向角 (deg) (heading_pitch_roll_id 帧)
float32 pitch                                   # 俯仰角 (deg) (heading_pitch_roll_id 帧)
float32 roll                                    # 翻滚角 (deg) (heading_pitch_roll_id 帧)
float32 heading                                 # 航迹角 (deg) (heading_pitch_roll_id 帧)
float32[3] euler_stdev                          # 姿态角西格玛 [0]roll [1]pitch [2]yaw (deg) (heading_pitch_roll_sigma_id 帧)

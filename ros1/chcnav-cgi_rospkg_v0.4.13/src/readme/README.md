# CHCNAV ROS1 驱动

本驱动（`chcnav` 功能包）用于接入华测导航 CGI 系列组合导航设备：通过 **串口 / TCP / UDP / 文件** 读取设备输出的混合协议数据（华测 CGI 自定义二进制协议 + NMEA 协议 + NovAtel 二进制协议），完成分类、校验与解析，并发布为 ROS1 话题；同时支持通过 NTRIP 在设备无网络时转发差分数据辅助固定。

| 版本 | 更改说明 | 更改人 | 日期 |
| --- | --- | --- | --- |
| V0.4 | 初版 | 吴其荣 | 2023-04-10 |
| V0.4.1 | 更新 UDP 文档 | 吴其荣 | 2023-04-18 |
| V0.4.2 | 更新环境准备文档 | 张小镛 | 2023-08-16 |
| V0.4.11 | 支持 ARM 架构 | 程彦淇 | 2025-12-05 |
| V0.4.12 | 支持 BESTPOSB、TCP 断链重连，以及 demo_9 的标准消息转换 | 王延祥 | 2026-04-17 |
| V0.4.13 | README文档重构，修改 devimu 加速度的变量名称 | 王延祥 | 2026-12-04 |

---

## 目录

- [1. 快速开始](#1-快速开始)
- [2. 话题说明](#2-话题说明)
- [3. 设备端配置](#3-设备端配置)
- [4. 运行示例（demo）](#4-运行示例demo)
- [5. 坐标系与角度约定](#5-坐标系与角度约定)
- [6. 时间戳说明](#6-时间戳说明)
- [7. 常见问题排查](#7-常见问题排查)
- [附录](#附录)

---

## 1. 快速开始

### 1.1 前置条件

- 已安装 ROS1 **Melodic** (Ubuntu 18.04)、ROS1 **Noetic** (Ubuntu 20.04) 之一。推荐安装 `ros-<发行版>-desktop-full`。若使用 `ros-base`，需要自行补齐 `roscpp`、消息生成、`geometry_msgs`、`tf`、`tf2_ros` 和 `sensor_msgs` 等依赖。环境搭建见[附录 A](#附录-aros1-环境搭建)。
- 设备已按 [3. 设备端配置](#3-设备端配置) 开启协议输出（推荐： `HCINSPVATZCB`、`GPCHC`、`GPGGA`）。

### 1.2 编译

```shell
# 进入工作空间根目录（chcnav-cgi_rospkg_v0.4.13 或你自己解压的目录）
cd chcnav-cgi_rospkg_v0.4.13
# 确认 src 目录是 chcnav 功能包，包含 package.xml 和 CMakeLists.txt
ls ./src
# 导入 ROS 环境（以 Noetic 为例，Melodic 用户将 noetic 改为 melodic）
source /opt/ros/noetic/setup.bash
# 编译
catkin_make
# 导入运行环境
source ./devel/setup.bash
```

### 1.3 串口权限（仅串口方式需要）

将当前用户加入 `dialout` 组（一次配置，永久生效，需重新登录）：

```shell
sudo usermod -aG dialout $USER
```

或临时授权：`sudo chmod 777 /dev/ttyUSB0`

### 1.4 运行

在工作空间根目录下，使用源码中的 launch 文件启动：

```shell
# 以串口 demo 为例
roslaunch chcnav demo_1.launch
```

### 1.5 验证

```shell
rostopic list
# 应能看到
#   /chcnav/nmea_sentence
#   /chcnav/hc_sentence
#   /chcnav/devpvt
#   /chcnav/devimu
#   /chcnav/bestpos
#   /chcnav/bestpos/fix

rostopic echo /chcnav/devpvt     # 有持续输出即说明链路正常（需输出 HCINSPVATZCB 协议）
```

无输出时，请按[第 7 节](#7-常见问题排查)检查设备输出、端口参数和数据链路。

---

## 2. 话题说明

驱动从输入数据流中识别任一受支持协议并发布到对应话题：

| 话题 | 协议 / 来源 | 消息类型 | 校验 / 备注 |
| --- | --- | --- | --- |
| `/chcnav/nmea_sentence` | NMEA（`$` 开头、`*XOR` 结尾，如 GPGGA / GPCHC / GPRMC） | `chcnav/string` | 接入节点校验 XOR 和 `\r\n` 后发布；字符串不含 `\r\n` |
| `/chcnav/hc_sentence` | 华测 CGI 自定义协议（header 格式，如 HCINSPVATZCB、HCRAWIMUB）+ Novatel BESTPOSB | `chcnav/hc_sentence` | 原始二进制透传，发布前不做 CRC32 |
| `/chcnav/devpvt` | `HCINSPVATZCB` | `chcnav/hcinspvatzcb` | 校验 CRC32 后发布 |
| `/chcnav/devimu` | `HCRAWIMUIB` | `chcnav/hcrawimub` | 校验 CRC32 后发布 |
| `/chcnav/bestpos` | NovAtel `BESTPOSB` | `chcnav/bestpos` | 检查消息号、长度、同步头和 CRC32 后发布 |
| `/chcnav/bestpos/fix` | `BESTPOSB` 转换 | `sensor_msgs/NavSatFix` | 与 `/chcnav/bestpos` 同由 `bestpos_process_node` 发布 |
| `/chcnav_fix_demo/fix` | `/chcnav/devpvt` 转换 | `sensor_msgs/NavSatFix` | 仅启动 `demo_9.launch` 或 `demo_10.launch` 时发布 |
| `/chcnav_fix_demo/imu` | `/chcnav/devpvt` 转换 | `sensor_msgs/Imu` | 仅启动 `demo_9.launch` 或 `demo_10.launch` 时发布 |

说明：

- 多个接入节点可以同时运行，数据会汇入相同的公共话题。`header.frame_id` 使用接入节点的 `name`，可据此区分数据来源。每个接入节点还订阅自己的私有 `write` 话题，完整名称形如 `/chcnav/<接入节点名>/write`，消息类型为 `chcnav/int8_array`，用于向设备写回二进制数据。

- ROS1 版本支持串口、TCP Client、UDP 和文件输入。TCP Server、CAN、HEADINGB 话题及读写开关不属于当前 ROS1 实现。

各话题的字段定义和实时数据可通过下方命令查看；消息字段完整定义位于 `msg/` 目录。

### 2.1 nmea_sentence

NMEA 语句字符串，内容包含末尾校验位，不含 `\r\n`。

```text
std_msgs/Header header
string sentence       # NMEA 字符串，含末尾校验位，不含 \r\n
```

输出示例（`rostopic echo /chcnav/nmea_sentence`）：

```shell
header: 
  seq: 1607
  stamp: 
    secs: 1681192043
    nsecs:  83602180
  frame_id: "tcp_7532"
sentence: "$GPCHC,2257,193659.20,306.45,-1.60,2.47,0.29,0.02,0.08,-0.0429,-0.0278,0.9971,31.15954132,121.17834522,42.26,0.000,-0.010,0.006,0.010,28,27,61,0,2*55"
```

### 2.2 hc_sentence

华测 CGI 自定义协议的原始二进制串（echo 时按十进制显示）。

```text
std_msgs/Header header
int16 msg_id          # 协议消息号
int8[] data           # 完整二进制帧
```

该话题包含 CGI 自定义协议和 NovAtel 原始帧。接入节点只负责分帧和分类；`data` 发布前不做 CRC32 校验，校验由下游解析节点完成。

输出示例（`rostopic echo /chcnav/hc_sentence`）：

```shell
header: 
  seq: 1118
  stamp: 
    secs: 1681192120
    nsecs: 802141745
  frame_id: "tcp_7532"
msg_id: 4609
data: [-86, -52, 72, 67, 14, 1, 1, 18, -47, 8, 96, 48, -116, 11, 108, 8, 61, 0, 0, 0, 0, 0, -47, 8, 102, 102, 102, 102, 70, -90, 7, 65, -75, 102, -46, -100, -38, 40, 63, 64, 28, -39, -26, -60, 105, 75, 94, 64, -8, 35, 38, 66, 120, -100, 42, 65, -62, -77, -29, 59, -85, -27, -52, -69, -67, 3, -106, -68, -16, -24, -58, -65, 25, 37, 29, 64, 88, 123, -24, 66, 43, 78, -108, 63, -117, 78, -107, 63, -85, -106, 56, 64, 37, -106, 29, 62, 79, 85, 29, 62, 95, 83, 58, 62, 0, 0, -76, 66, 0, 0, -76, 66, -26, -20, -61, 67, -64, 124, -108, 62, 51, -125, -111, 59, -102, 65, -106, 61, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -54, 40, 25, 60, 0, 0, 0, 0, 84, -62, 115, 67, 97, 0, 0, 0, 0, 0, 41, 0, 41, 0, 18, 0, -70, 97, 32, 63, 2, 0, 1, 0, -64, 124, -108, 62, 51, -125, -111, 59, -102, 65, -106, 61, -76, 52, 47, -67, -80, -28, -35, -68, -4, 93, 127, 63, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 110, 68, -89, 63, -89, -54, -110, 63, -49, 122, 84, 63, -106, 39, -58, 63, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -41, -93, -16, -66, 41, 92, -81, -64, -41, -93, 48, -64, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 35, 74, 71, -55]
```

### 2.3 devpvt（HCINSPVATZCB）

组合导航 PVT 结果。关键字段：

- 时间：`week`（GPS 周）、`second`（GPS 周内秒）
- 位置：`latitude`/`longitude`（deg）、`altitude`（m）、`position_stdev[3]`
- 姿态：`roll`/`pitch`/`yaw`（deg）及 `euler_stdev[3]`、`heading`（deg）、`heading2`（deg），角度约定见 [5. 坐标系与角度约定](#5-坐标系与角度约定)
- 速度：`speed`（地面速度）、`enu_velocity`（东北天，m/s）及 `enu_velocity_stdev[3]`、`vehicle_linear_velocity`（车辆系）
- IMU：`vehicle_angular_velocity`（车辆系角速度）、`vehicle_linear_acceleration`（车辆系加速度）、`vehicle_linear_acceleration_without_g`（车辆系加速度，无重力）、`raw_angular_velocity`（原始角速度，车辆系）、`raw_acceleration`（原始加速度，车辆系，含重力）
- 状态：`stat[0]` 组合状态（0 初始化 / 1 卫导 / 2 组合导航 / 3 纯惯导）；`stat[1]` GNSS 状态（0 不定位不定向 / 1 单点 / 2 伪距差分 / 3 组合推算 / 4 RTK 固定 / 5 RTK 浮点 / 6~9 对应不定向变体）
- 质量：`age`（差分龄期 s）、`ns`/`ns2`（主/辅天线卫星数）、`leaps`（闰秒）、`hdop`/`pdop`/`vdop`/`tdop`/`gdop`（精度因子）
- 杆臂与安装角：`ins2gnss_vector`、`ins2body_angle`（Z-X-Y 顺序旋转）、`gnss2body_vector`、`gnss2body_angle_z`
- 其它：`warning`（异常标识）、`sensor_used`（传感器使用标识）

输出示例（`rostopic echo /chcnav/devpvt`，节选）：

```shell
header: 
  seq: 1620
  stamp: 
    secs: 1681192220
    nsecs: 400000095
  frame_id: "tcp_7532"
latitude: 31.1595609221
longitude: 121.178326001
altitude: 41.6362113953
position_stdev: [1.1977519989013672, 1.12064790725708, 2.784872531890869]
undulation: 10.6632003784
roll: 2.49328041077
pitch: -1.55978727341
yaw: -105.749206543
euler_stdev: [90.0, 90.0, 290.25628662109375]
speed: 0.00591935124248
heading: 0.0
heading2: 105.749206543
enu_velocity: 
  x: 0.000335961725796
  y: -0.00590980937704
  z: -0.0211292114109
enu_velocity_stdev: [0.15023864805698395, 0.15304626524448395, 0.18492937088012695]
vehicle_angular_velocity: 
  x: 0.318303674459
  y: 0.020589446649
  z: 0.0847927108407
vehicle_linear_velocity: 
  x: 0.0
  y: 0.0
  z: 0.0
vehicle_linear_acceleration: 
  x: 0.0
  y: 0.0
  z: 0.0
vehicle_linear_acceleration_without_g: 
  x: 0.0
  y: 0.0
  z: 0.0
raw_angular_velocity: 
  x: 0.318303674459
  y: 0.020589446649
  z: 0.0847927108407
raw_acceleration: 
  x: -0.0434497259557
  y: -0.0271972920746
  z: 0.997847795486
stat: [1, 6]
age: 0.0
ns: 41
ns2: 41
leaps: 18
hdop: 0.595272839069
pdop: 1.18467915058
vdop: 1.02426314354
tdop: 0.719998300076
gdop: 1.38631248474
ins2gnss_vector: 
  x: 0.0
  y: 0.0
  z: 0.0
ins2body_angle: 
  x: 0.0
  y: 0.0
  z: 0.0
gnss2body_vector: 
  x: -0.469999998808
  y: -5.48000001907
  z: -2.75999999046
gnss2body_angle_z: 0.0
warning: 2
sensor_used: 1
```

### 2.4 devimu（HCRAWIMUIB）

解析 `HCRAWIMUIB` 报文，发布字段包括：

- `week`、`second`：GPS 周和周内秒；
- `angular_velocity`：设备原始三轴角速度（deg/s）；
- `linear_acceleration`：设备原始三轴加速度（协议字段含重力）；
- `temp`：IMU 温度（℃）；
- `err_status`：异常标识；
- `yaw`：Z 轴陀螺积分航向（系数 0.01，完整帧提供）；
- `receiver`：预留字段。

输出示例（`rostopic echo /chcnav/devimu`）：

```shell
header:
  seq: 1106
  stamp:
    secs: 1735870604
    nsecs: 440000057
  frame_id: "c_rs232"
week: 2347
second: 440222.44
angular_velocity:
  x: 0.399196624756
  y: 0.00500373821706
  z: 0.11791343987
linear_acceleration:
  x: -0.009342151694
  y: 0.00973399356008
  z: 0.999167382717
temp: 35.4000015259
err_status: 0
yaw: 0
receiver: 0
```

### 2.5 bestpos（NovAtel BESTPOSB）

NovAtel 的 GNSS 定位结果，此外 `/chcnav/bestpos/fix` 是同一 BESTPOS 数据转换得到的 `sensor_msgs/NavSatFix`：经纬高取自 `lat`、`lon`、`hgt`，对角协方差为 `lat_stdev²`、`lon_stdev²`、`hgt_stdev²`，`service` 为 `SERVICE_GPS`。解状态和定位类型符合源码中的有效类型表时，`status.status` 为 `STATUS_FIX`，否则为 `STATUS_NO_FIX`。

输出示例（`rostopic echo /chcnav/bestpos`）：

```shell
header:
  seq: 21
  stamp:
    secs: 1796370521
    nsecs: 799999952
  frame_id: "tcp_7532"
gps_week_number: 2447
gps_week_milliseconds: 460121800
sol_status: 0
pos_type: 16
lat: 31.1595901471
lon: 121.178496644
hgt: 27.4156258507
undulation: 10.531124115
datum_id: 61
lat_stdev: 2.76010394096
lon_stdev: 2.41525745392
hgt_stdev: 3.28194522858
stn_id: "0"
diff_age: 0.0
sol_age: 0.0
num_svs: 25
num_sol_svs: 22
num_sol_l1_svs: 22
num_sol_multi_svs: 0
reserved: 1
ext_sol_stat: 18
galileo_beidou_sig_mask: 18
gps_glonass_sig_mask: 81
```

### 2.6 fix（demo_9 / demo_10）

ROS 标准 GNSS 定位消息 `sensor_msgs/NavSatFix`，由 [demo_9 / demo_10](#48-demo_9--demo_10fiximu-转换) 中的 `chcnav_fix_demo` 节点将 `devpvt` 转换后发布。

- 经纬高取自 `devpvt`；
- `status.status`：`stat[1]` 为 4 或 8（RTK 固定）时为 0，否则为 -1；
- `status.service` 固定为 4。

输出示例（`rostopic echo /chcnav_fix_demo/fix`）：

```shell
header:
  seq: 196
  stamp:
    secs: 1796371037
    nsecs:         0
  frame_id: "tcp_7532"
status:
  status: -1
  service: 4
latitude: 31.1596264226
longitude: 121.178494841
altitude: 66.2947692871
position_covariance: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
position_covariance_type: 0
```

### 2.7 imu（demo_9 / demo_10）

ROS 标准 IMU 消息 `sensor_msgs/Imu`，由 [demo_9 / demo_10](#48-demo_9--demo_10fiximu-转换) 中的 `chcnav_fix_demo` 节点将 `devpvt` 转换后发布。

- 数据为**车辆坐标系**，加速度未做重力补偿（取自 `vehicle_linear_acceleration`）；
- 角速度已由 deg/s 转为 **rad/s**；
- `orientation` 四元数由 `roll`、`-pitch` 及 `heading2` 换算的航向生成（`yaw <= 180` 时取 `-heading2`，否则取 `360 - heading2`）；
- `header.stamp` 为**系统时间**（与 `devpvt` 的 GPS 时间不同）。

输出示例（`rostopic echo /chcnav_fix_demo/imu`）：

```shell
header:
  seq: 267
  stamp:
    secs: 1736930085
    nsecs: 913261425
  frame_id: "c_rs232"
orientation:
  x: -0.0035294843186
  y: 0.000207338334191
  z: -0.726085301617
  w: -0.687595545744
orientation_covariance: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
angular_velocity:
  x: 0.0
  y: 0.0
  z: 0.0
angular_velocity_covariance: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
linear_acceleration:
  x: -0.004551357124
  y: 0.00540903629735
  z: 0.999696493149
linear_acceleration_covariance: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
```

---

## 3. 设备端配置

以 CGI-430 为例，配置均通过连接 CGI 设备热点后进入设备 Web 页面完成。如果是 CGI-230，则通过发送指令的方式配置输出，例如 `log com1 gpchc ontime 0.1`。

### 3.1 串口

1. 进入 `惯导 -> 输出配置`，在 **串口C设置** 中开启所需协议。
2. 推荐配置：开启 `HCINSPVATZCB`、`GPCHC`、`GPGGA`，其余关闭。
3. 串口波特率在 `I/O设置` 页面中修改。

![配置页面](images/配置页面.png)
![串口配置1](images/串口配置1.png)
![串口配置2](images/串口配置2.png)

> **带宽注意**：串口带宽 ≈ 波特率/10 字节每秒（460800 波特率约 46080 B/s）。若开启协议的总输出带宽超过串口带宽，会出现数据积压延时（收到几秒前的数据）。提高协议频率前请先估算带宽。

### 3.2 TCP

进入 `I/O设置 -> I/O设置`，在 `TCP Server` 中开启所需协议（ROS1 驱动的 `type=tcp` 是 TCP Client）。

![tcp配置页面](images/tcp配置页面.png)
![tcp配置](images/tcp配置.png)

通过 `host` / `port` 指定设备地址。连接成功会打印 `connect server success`；检测到断链后会自动尝试重连，成功后打印 `tcp reconnect success!` 并重置协议解析器。拔网线等没有及时通知本端的断链，不一定会立即出现告警。

### 3.3 UDP

进入 `I/O设置 -> I/O设置`，在 `TCP/UDP_Client` 中开启所需协议。端口号自定，**IP 填写运行 ROS1 的 PC 的地址**。

![udp配置页面](images/udp配置页面.png)
![udp配置](images/udp配置.png)
![udp_ip地址](images/udp_ip地址.png)

---

## 4. 运行示例（demo）

`src/launch/` 下每个 demo 均为 ROS1 XML launch 文件，本章逐个说明。

### 4.0 节点组成

每个 demo 由以下节点组合而成（节点关系以 `demo_3` 为例）：

![demo3节点关系](images/demo3节点关系.png)

- **hc_msg_parser_launch_node（数据接入 / 分包节点）**：从串口/TCP/UDP/文件读取混合数据流，按协议分类后发布到 `hc_sentence`、`nmea_sentence`。通过 `type` 参数选择数据源类型，不同数据源所需参数见各 demo 小节。同时订阅私有话题 `write`（`chcnav/int8_array`）：向该话题发布的二进制数据会写回串口/TCP 连接的设备（NTRIP 差分下发即依赖此话题）。
- **hc_cgi_protocol_process_node（协议解析节点）**：订阅 `hc_sentence`，对二进制协议做 CRC32 校验后解析，发布 `devpvt`（HCINSPVATZCB）、`devimu`（HCRAWIMUIB）。
- **bestpos_process_node（BESTPOSB 解析节点）**：订阅 `hc_sentence`，校验并解析 NovAtel `BESTPOSB`，发布 `bestpos` 和 `bestpos/fix`。
- **ntrip_server_launch_node（NTRIP 节点）**：仅 demo_6 使用。

所有 `hc_msg_parser_launch_node` 均支持以下通用参数：

| 参数名 | 类型 | 默认值 | 描述 |
| --- | --- | --- | --- |
| `type` | string | 无 | `serial` / `tcp` / `udp` / `file` |
| `rate` | int | 1000 | 每秒解析协议的最大数量 |

### 4.1 demo_1（串口）

最常用的入门示例。需先按 [3.1 串口](#31-串口) 配置设备，并完成 [1.3 串口权限](#13-串口权限仅串口方式需要)。

```xml
<?xml version="1.0" encoding="UTF-8"?>
<launch>
    <group ns="chcnav">
        <!-- hc_cgi_protocol_process_node -->
        <node pkg="chcnav" type="hc_cgi_protocol_process_node" name="hc_topic_driver" output="screen"/>

        <node pkg="chcnav" type="bestpos_process_node" name="bestpos_process_node" output="screen"/>

        <!-- hc_msg_parser_launch_node  -->
        <node pkg="chcnav" type="hc_msg_parser_launch_node" name="c_rs232" output="screen">
            <!-- serial settings -->
            <param name="type" value="serial"/>
            <param name="rate" value="1000"/>         <!-- 节点每秒解析最大协议数量 -->
            <param name="port" value="/dev/ttyUSB0"/> <!-- 串口路径 -->
            <param name="baudrate" value="460800"/>      <!-- 波特率 -->
            <!-- serial settings end -->
        </node>
    </group>
</launch>
```

参数说明：

| 参数名     | 类型   | 默认值       | 描述                                 |
| ---------- | ------ | ------------ | ------------------------------------ |
| `port`     | string | 无           | 串口路径，如 `/dev/ttyUSB0`          |
| `baudrate` | int    | 115200       | 波特率，与设备串口配置一致           |
| `databits` | int    | 8            | 数据位（一般用默认值）               |
| `stopbits` | int    | 1            | 停止位（一般用默认值）               |
| `parity`   | string | None         | 校验位 None/Odd/Even（一般用默认值） |

### 4.2 demo_2（TCP）

需先按 [3.2 TCP](#32-tcp) 配置设备。ROS1 作为 TCP Client 连接设备 TCP Server。

```xml
<?xml version="1.0" encoding="UTF-8"?>
<launch>
    <group ns="chcnav">
        <!-- hc_cgi_protocol_process_node -->
        <node pkg="chcnav" type="hc_cgi_protocol_process_node" name="hc_topic_driver" output="screen"/>

        <node pkg="chcnav" type="bestpos_process_node" name="bestpos_process_node" output="screen"/>

        <!-- hc_msg_parser_launch_node -->
        <node pkg="chcnav" type="hc_msg_parser_launch_node" name="tcp_7532" output="screen">
            <!-- tcp settings -->
            <param name="type" value="tcp"/>
            <param name="rate" value="1000"/>           <!-- 节点每秒解析最大协议数量 -->
            <param name="host" value="172.28.48.1"/>  <!-- ip 地址 -->
            <param name="port" value="12003"/>           <!-- 端口号 -->
            <!-- tcp settings end -->
        </node>
    </group>
</launch>
```

参数说明：

| 参数名 | 类型   | 默认值 | 描述                                                         |
| ------ | ------ | ------ | ------------------------------------------------------------ |
| `host` | string | 无     | 设备 IP 地址 |
| `port` | int    | 无     | 端口号，与设备 TCP 配置一致                                  |

### 4.3 demo_3（UDP）

需先按 [3.3 UDP](#33-udp) 配置设备。

```xml
<?xml version="1.0" encoding="UTF-8"?>
<launch>
    <group ns="chcnav">
        <!-- hc_cgi_protocol_process_node -->
        <node pkg="chcnav" type="hc_cgi_protocol_process_node" name="hc_topic_driver" output="screen"/>

        <node pkg="chcnav" type="bestpos_process_node" name="bestpos_process_node" output="screen"/>

        <!-- hc_msg_parser_launch_node -->
        <node pkg="chcnav" type="hc_msg_parser_launch_node" name="udp_7531" output="screen">
            <!-- udp settings -->
            <param name="type" value="udp"/>
            <param name="rate" value="1000"/>           <!-- 节点每秒解析最大协议数量 -->
            <param name="port" value="9906"/>           <!-- 端口号 -->
            <!-- udp settings end -->
        </node>
    </group>
</launch>
```

参数说明：

| 参数名 | 类型 | 默认值 | 描述                                                         |
| ------ | ---- | ------ | ------------------------------------------------------------ |
| `port` | int  | 无     | 监听端口号，与设备 UDP 配置中填写的端口一致（无需 `host` 参数） |

### 4.4 demo_4（TCP + 串口混合）

多数据源并行接入：需同时完成设备的 TCP 与串口配置。不同解析节点的数据发布到同一话题，通过节点 `name`（即消息的 `frame_id`）区分来源。除本例的 TCP + 串口外，也可按同样方式追加更多节点。

```xml
<node pkg="chcnav" type="hc_msg_parser_launch_node" name="tcp_7532" output="screen">
    <param name="type" value="tcp"/>
    <param name="rate" value="1000"/>
    <param name="host" value="192.168.200.1"/>
    <param name="port" value="9904"/>
</node>
<node pkg="chcnav" type="hc_msg_parser_launch_node" name="c_rs232" output="screen">
    <param name="type" value="serial"/>
    <param name="rate" value="1000"/>
    <param name="port" value="/dev/ttyUSB0"/>
    <param name="baudrate" value="460800"/>
</node>
```

### 4.5 demo_5（文件离线解析）

解析事先录制的协议原始数据文件，并将解析结果记录到 `devel/lib/chcnav/xxx_sentence_record` 文件中。

```xml
<?xml version="1.0" encoding="UTF-8"?>
<launch>
    <node pkg="chcnav" type="record_msg_to_file" name="record_msg_to_file" output="screen"/>

    <group ns="chcnav">
        <!-- hc_topic_driver -->
        <node pkg="chcnav" type="hc_cgi_protocol_process_node" name="hc_topic_driver" output="screen"/>

        <node pkg="chcnav" type="bestpos_process_node" name="bestpos_process_node" output="screen"/>

        <!-- hc_msg_parser_launch_node -->
        <node pkg="chcnav" type="hc_msg_parser_launch_node" name="file" output="screen">
            <!-- file settings -->
            <param name="type" value="file"/>
            <param name="path" value="xxxxxxxxxxxxxxxxxxxxx协议文件绝对路径xxxxxxxxxxxx"/>
            <param name="rate" value="1000"/>
            <!-- file settings end -->
        </node>
    </group>

</launch>
```

参数说明：

| 参数名 | 类型   | 默认值 | 描述                       |
| ------ | ------ | ------ | -------------------------- |
| `path` | string | 无     | 协议原始数据文件的绝对路径 |

> 注意：需在终端按 `Ctrl+C` 关闭进程后才能获取完整的记录文件。

### 4.6 demo_6（NTRIP 差分辅助固定）

当设备本身无法直接接入互联网时，可由 PC 端代理差分数据：驱动接收设备输出的 `$GPGGA` 上传至 NTRIP 服务器，并将服务器返回的差分数据经串口下发给设备，辅助 RTK 固定。

该方案适用于以下场景：

- 设备仅具备串口或 TCP 通信能力，且没有直接联网条件；
- 设备能够输出 `$GPGGA` 数据，并可接收差分数据；
- 需要通过可联网的 PC 端转发完成差分辅助定位。

如果设备通过串口通信，可直接使用 `demo_6.launch` 示例：

```xml
<launch>
    <group ns="chcnav">
        <!-- hc_msg_parser_launch_node -->
        <node pkg="chcnav" type="hc_msg_parser_launch_node" name="c_rs232" output="screen">
            <param name="type" value="serial"/>
            <param name="rate" value="1000"/>
            <param name="port" value="/dev/ttyUSB0"/>
            <param name="baudrate" value="460800"/>
        </node>

        <!-- hc_cgi_protocol_process_node -->
        <node pkg="chcnav" type="hc_cgi_protocol_process_node" name="hc_topic_driver" output="screen"/>
        <node pkg="chcnav" type="bestpos_process_node" name="bestpos_process_node" output="screen"/>

        <!-- ntrip_server -->
        <node pkg="chcnav" type="ntrip_server_launch_node" name="ntrip_server" output="screen">
            <param name="frame_id" value="c_rs232"/>
            <param name="login_type" value="third_cors"/>

            <param name="host" value="119.3.136.126"/>
            <param name="port" value="8002" type="string"/>
            <param name="mountpoint" value="RTCM33"/>
            <param name="username" value="" type="string"/>
            <param name="password" value="" type="string"/>

            <remap from="/chcnav/ntrip_server/differential_data" to="/chcnav/c_rs232/write"/>
            <remap from="/chcnav/ntrip_server/ntrip_source" to="/chcnav/nmea_sentence"/>
        </node>
    </group>
</launch>
```

如果设备采用单条 TCP 双向连接，且设备为 TCP Server，可使用 `type="tcp"`；需相应修改 `frame_id` 和差分数据的 `write` 话题 remap。

**话题**：

- 订阅 `ntrip_source`（`chcnav/string`）：GGA 数据来源，通常 remap 自 `/chcnav/nmea_sentence`
- 发布 `differential_data`（`chcnav/int8_array`）：差分数据，需 remap 到解析节点的 `write` 话题以写回设备

`ntrip_server` 节点的 `frame_id` 需与接收 `$GPGGA` 的解析节点 `name` 一致。示例使用第三方 CORS（`login_type = third_cors`），运行前按实际服务填写上方 launch 示例中的地址、端口、挂载点及账号密码。

### 4.7 demo_7 / demo_8（时间均匀度测试）

分别对 TCP（demo_7）、串口（demo_8）数据做发布间隔稳定性测试，用于检测丢包、校验失败、传输延迟。launch 在 TCP / 串口示例的基础上增加一个记录节点：

```xml
<node pkg="chcnav" type="time_uniformity_node" name="time_uniformity_node" output="screen"/>
```

`demo_8.launch` 中的 `speed` 不会被接入节点读取。若需使用 460800 波特率，请将参数名改为 `baudrate`；否则节点会采用默认的 115200。

测试步骤与结果分析见 [附录 B](#附录-b时间均匀度测试)。

### 4.8 demo_9（串口 + fix/imu 转换）

`demo_9` 将 `devpvt` 转换为标准的 `sensor_msgs/Imu` 与 `sensor_msgs/NavSatFix`，源码见 `src/src/demo/chcnav_fix_demo.cpp`。发布的 `/chcnav_fix_demo/fix`、`/chcnav_fix_demo/imu` 话题的字段说明与输出示例见 [2.6](#26-fixdemo_9--demo_10)、[2.7](#27-imudemo_9--demo_10)。

```xml
<launch>
    <group ns="chcnav">
        <node pkg="chcnav" type="hc_cgi_protocol_process_node" name="hc_topic_driver" output="screen"/>
        <node pkg="chcnav" type="bestpos_process_node" name="bestpos_process_node" output="screen"/>
        <node pkg="chcnav" type="hc_msg_parser_launch_node" name="c_rs232" output="screen">
            <param name="type" value="serial"/>
            <param name="rate" value="1000"/>
            <param name="port" value="/dev/ttyUSB0"/>
            <param name="baudrate" value="460800"/>
        </node>
    </group>
    <node pkg="chcnav" type="chcnav_fix_demo" name="chcnav_fix_demo" output="screen"/>
</launch>
```

同时发布静态 TF：`map -> chcnav -> c_rs232`（供 RViz 显示使用）。

`demo_10.launch` 使用 TCP 接入，转换节点和话题与 `demo_9` 相同。消息的 `frame_id` 为 `tcp_7532`，静态 TF 仍发布到 `c_rs232`；在 RViz 中显示 TCP 的 IMU 数据时需提供通往 `tcp_7532` 的 TF。

**RViz 可视化**：

```shell
sudo apt install ros-${ROS_DISTRO}-imu-tools   # RViz 显示 Imu 消息需要该插件
rosrun rviz rviz                              # Add -> Imu，Topic 选择 /chcnav_fix_demo/imu
```

---

## 5. 坐标系与角度约定

`devpvt` 中存在三个易混淆的航向角，约定不同：

| 字段 | 含义 | 取值范围 | 方向约定 |
| --- | --- | --- | --- |
| `yaw` | 组合航向（默认车体系） | [-180, +180] | 右手定则，逆时针为正 |
| `heading` | 速度航向（航迹角） | [0, 360] | 顺时针为正 |
| `heading2` | 组合航向（车体系，卫导模式输出双天线航向，组合模式输出组合航向） | [0, 360] | 顺时针为正 |

> 注意：驱动发布的自定义消息角度单位为 **deg**，与 REP-103（rad、ENU）不一致；转换为标准 `sensor_msgs/Imu`、`sensor_msgs/NavSatFix` 的做法见 [4.8 demo_9 / demo_10](#48-demo_9--demo_10fiximu-转换)。

---

## 6. 时间戳说明

- `nmea_sentence`、`hc_sentence`：`header.stamp` 为**系统接收时间**。
- `devpvt`、`devimu`：`header.stamp` 为协议内的 **GPS 时间**（非系统时间）换算得到的 UTC 时间戳。换算公式（单位：秒）：

  ```
  unix_seconds = gps_week * 604800 + gps_seconds_of_week + 315964800 - leap_seconds
  ```

  其中 `315964800` 为 GPS 时间起点（1980-01-06）与 Unix 时间起点（1970-01-01）的秒差。`devpvt` 使用 `HCINSPVATZCB` 中的 `leaps`，`devimu` 使用最近一次解析得到的 `leaps`（初始值为 18 秒）。
- `bestpos`、`bestpos/fix`：`header.stamp` 由 `BESTPOSB` 中的 GPS 周和周内毫秒换算，ROS1 的 `bestpos_process_node` 未扣除闰秒：

  ```
  unix_seconds = gps_week * 604800 + gps_week_milliseconds / 1000 + 315964800
  ```

- `/chcnav_fix_demo/fix` 沿用 `devpvt` 的时间戳；`/chcnav_fix_demo/imu` 为回调时的系统时间。

---

## 7. 常见问题排查

**`rostopic list` 看不到 /chcnav 话题** → 检查编译是否成功、launch 是否成功启动。订阅自定义消息前，在当前终端执行 `source devel/setup.bash`。

**话题无数据** → 驱动未收到设备数据：

1. 检查设备端协议输出配置（[3. 设备端配置](#3-设备端配置) 的推荐配置）；
2. 用第三方工具（如 `cutecom`、`nc`）确认串口/TCP 链路本身有无数据；
3. 串口方式确认设备路径与访问权限，并确认串口未被其他程序占用。

**`devpvt` 无数据但 `hc_sentence` 有数据** → 设备未开启 `HCINSPVATZCB` 协议输出，或 CRC 校验失败（终端会打印 `crc32 check failed!`）。

**`bestpos` 无数据但 `hc_sentence` 有数据** → 检查 `bestpos_process_node` 是否启动，以及输入是否包含消息号为 42、长度为 104 字节且通过校验的 `BESTPOSB` 帧。

**收到的数据延时数秒** → 串口带宽不足，降低协议输出频率或提高波特率（见 [3.1 串口](#31-串口) 的带宽计算）。

**串口高频（100Hz）输出时间不均匀** → 受 USB 串口驱动 `latency_timer` 限制：

```shell
cat /sys/bus/usb-serial/devices/ttyUSB0/latency_timer   # 查看当前值（默认 16ms）
sudo sh -c 'echo 1 > /sys/bus/usb-serial/devices/ttyUSB0/latency_timer'   # 设为 1ms 后重启驱动
```

---

## 附录

### 附录 A：ROS1 环境搭建

根据你使用的 Ubuntu 版本选择对应的 ROS1 发行版：

| ROS1 发行版 | Ubuntu 版本 |
| --- | --- |
| Melodic | Ubuntu 18.04 |
| Noetic | Ubuntu 20.04 |

按 [ROS 官方安装文档](http://wiki.ros.org/ROS/Installation) 配置对应发行版的软件源。以 Melodic 为例（Noetic 用户将 `melodic` 替换为 `noetic`）：

```shell
sudo apt update
sudo apt install ros-melodic-desktop-full
sudo rosdep init
rosdep update
echo "source /opt/ros/melodic/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

安装后按 [1.2 编译](#12-编译) 编译驱动。

### 附录 B：时间均匀度测试

用于评估话题消息发布间隔的稳定性（检测丢包、校验失败、传输延迟）。

**原理**：记录相邻两条消息的时间差，挂机一段时间后绘图并统计 max/min/average。

```shell
# 1. 运行测试节点（tcp 用 demo_7，串口用 demo_8），挂机一段时间后 Ctrl+C
roslaunch chcnav demo_7.launch

# 2. 记录文件生成于 devel/lib/chcnav/***_time_record

# 3. 绘图（需 python3 + numpy + matplotlib，在工作空间根目录执行）
python3 src/scripts/uniformity_process.py devel/lib/chcnav/nmea_time_record
# 输出图片：同目录 ***_time_record.jpg
```

![时间均匀度结果](images/时间均匀度结果.png)

**结果解读**：

- `average`：平均间隔（ms），`1000/average` 即实际频率；`max`/`min` 为最大/最小间隔。
- `hc_time_record`、`nmea_time_record` 记录的是**接收时间**，受网络/串口读取延迟影响。
- `devpvt_time_record`、`devimu_time_record` 记录的是协议内 **GPS 时间**，不受传输延迟影响。设备以固定频率输出时，波峰表示消息间隔变长，可能由丢包或校验失败造成。如下图，正常间隔为 10 ms，40 ms 的间隔对应少了 `(40-10)/10 = 3` 条消息：

![丢包情况](images/丢包情况.png)

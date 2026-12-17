# icv-teaching-car｜智能网联汽车教学小车

ESP32-S3 差速底盘 + WiFi 图传 + ROS2 Humble 上位机算力的教学平台。小车只做执行与传图，感知与决策全部在上位机，方便课堂讲解、分组调参和逐层验收。配套《保姆级搭建教程》随课程以在线文档发放。

> **第一次来，先看 [BEGINNER.md](BEGINNER.md)。** 里面有 12 步路线图、可直接复制的命令，和一张「报错症状对应表」。装完环境先跑 `python3 tools/preflight.py`，它会告诉你还差什么。

## 1. 系统结构

```
小车（ESP32-S3）                        上位机（Ubuntu 22.04 + ROS2 Humble）
  OV2640 摄像头  --HTTP MJPEG-->  camera_node --> /camera/image_raw
  TB6612 + 2×JGB37-520            lane_node   --> /lane/offset /lane/heading
  2×霍尔编码器（PCNT）             sign_node   --> /sign/speed_limit
  HC-SR04 超声波   <--UDP 5005 控制帧-- esp32_bridge <-- /cmd_vel
                  --UDP 5006 遥测帧-->              --> /odom + TF + /ultrasonic/range
```

- 上行视频：`multipart/x-mixed-replace` 的 MJPEG，VGA 约 15~20 fps。
- 下行控制：16 字节定长 UDP 帧，50 Hz，CRC16 校验，300 ms 无包自动停车。
- 上行遥测：28 字节定长 UDP 帧，20 Hz，含双轮累计计数、轮速、测距。

## 2. 目录

```
firmware/esp32s3_diffcar/       PlatformIO 工程（Arduino 框架）
  include/config.h              引脚、机械参数、PID 参数，改这里就够
  src/                          chassis 底盘 / sensors 传感器 / net 网络 / protocol 报文
ros2_ws/src/
  diffcar_bridge/               MJPEG 转 Image、UDP 转 cmd_vel / odom / Range
  diffcar_perception/           车道线检测、限速牌识别、超声波避障
  diffcar_bringup/              巡线 PID、任务状态机、launch 与参数
tools/
  preflight.py                  环境自检：系统、ROS、依赖、链路，一次说完
  check_link.py                 不进 ROS 的链路自检（会同时发控制帧）
  collect_sign_templates.py     限速牌模板采集
sandbox/                        沙盘布局图
```

## 3. 快速跑通

```bash
# 0) 环境自检，先看还缺什么
python3 tools/preflight.py

# 1) 先不装 ROS，确认链路与图像（同时以 50Hz 发控制帧，--v 0 表示不动）
python3 tools/check_link.py --car 192.168.4.1 --v 0

# 2) 编译 ROS2 工作空间
cd ros2_ws && colcon build --symlink-install && source install/setup.bash

# 3) 先只跑图传和网桥，手动验证底盘
ros2 launch diffcar_bringup manual.launch.py car_ip:=192.168.4.1
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}}"

# 4) 跑整套
ros2 launch diffcar_bringup bringup.launch.py car_ip:=192.168.4.1 use_rviz:=true
```

## 4. 关键约定（务必先看）

| 项 | 约定 |
|---|---|
| 速度单位 | 底盘对外 mm/s、mrad/s；ROS2 侧 m/s、rad/s |
| 角度符号 | 逆时针为正（左转为正），与 ROS 一致 |
| `/lane/offset` | 车道中心相对车体的横向偏差，**左正右负**，单位 m |
| `/lane/heading` | 车道方向相对车头的夹角，**左正右负**，单位 rad |
| 编码器倍频 | 4 倍频，`enc_cpr = 11 × 减速比 × 4 = 1320` |
| 符号修正 | 只在一处做：固件 `ENC_L_INVERT`/`ENC_R_INVERT` 或 ROS 侧 `left_sign`/`right_sign`，不要两边都翻 |

## 5. 许可

MIT，可自由用于教学与二次开发。

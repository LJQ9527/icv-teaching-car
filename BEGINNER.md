# 从零开始：新手路线图

这份文件是 `README.md` 的补充。README 讲系统长什么样，这里讲**第一次动手按什么顺序做、每步看到什么算成功、报错去哪查**。

完整讲解在在线文档《ESP32-S3 + ROS2 智能网联教学小车搭建与实训教程》里，本文件只做索引和自检。

---

## 一、先认清四层

这条链路有四层，任何一层断，表现出来都是「车不动」。所以排查要按层走，不能凭感觉换件。

| 层 | 它的职责 | 判断这一层好没好 |
|---|---|---|
| 硬件层 | 供电、接线、电机转向 | 手推车轮能顺滑转；上电不冒烟；万用表量 5V 在 4.8 到 5.2 之间 |
| 固件层 | 驱动电机、推 MJPEG、收发 UDP | 串口打印出 IP；浏览器能打开 `/stream` 看到画面 |
| 网络层 | 车和电脑互通 | `ping` 通；`tools/check_link.py` 能取到帧 |
| ROS 层 | 感知、决策、可视化 | `ros2 topic hz /camera/image_raw` 有数 |

**顺序不能颠倒。** 大多数「我照着做了但跑不起来」，都是前面一层没验就跳到后面。

---

## 二、第一次动手的 12 步

### 第 1 到 4 步：把环境装好（1 天）

1. **买齐件**。按教程 3.1 的 BOM 买，重点只有三条：主控必须是 N16R8、电机必须带霍尔编码器（6 线）、驱动必须是 TB6612。
2. **装 VS Code 加 PlatformIO 插件**（Windows）。装完重启 VS Code，左侧出现蚂蚁图标就算成功。
3. **装 Ubuntu 22.04**。虚拟机就行，但必须开两项：**USB 直通**（不开烧不进固件）和**桥接网卡**（不开收不到图传）。
4. **在 Ubuntu 里装 ROS2 Humble**。装完新开一个终端，`ros2 --help` 有输出就算成功。

### 第 5 步：环境自检

```bash
cd ~/icv-teaching-car
python3 tools/preflight.py
```

没有 FAIL 就可以往下。有 FAIL 按提示修，别跳。

### 第 6 到 9 步：把车做出来（1 天）

5. **接线**。按教程 4.2 的接线表接，**电机线先不接**（TB6612 的 PWMA/PWMB 空着），这样上电不会乱跑。
6. **上电，量电压**。万用表直流档量降压模块输出，4.8 到 5.2 之间才算过。
7. **烧固件**：

```bash
cd firmware/esp32s3_diffcar
pio run -t upload
pio device monitor -b 115200
```

8. **记下串口打印的 IP**。这一步看到 `wifi ok, ip=192.168.x.x` 才算过。

### 第 10 到 11 步：验证车和网络的链路

9. **另一个终端跑链路自检**，同时眼睛盯着轮子：

```bash
python3 tools/check_link.py --car 192.168.4.1 --v 0
```

`--v 0` 是「发控制帧但速度给 0」，先确认不失控。看到帧率数字、轮子不转，就对。然后改 `--v 80` 试慢速前进，再 `--v -80` 试后退；方向反了就在 `config.h` 里翻 `MOTOR_x_INVERT`。

10. **再跑一次 preflight，这次带车 IP**：

```bash
python3 tools/preflight.py --car 192.168.4.1
```

到这一步为止，硬件层、固件层、网络层都验完了。

### 第 12 步：进 ROS

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch diffcar_bringup manual.launch.py car_ip:=192.168.4.1
```

另开终端：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}}"
```

车动了，就说明整条链路通了。后面才是算法。

---

## 三、命令清单（复制即用）

```bash
# 环境自检（不带车）
python3 tools/preflight.py

# 环境自检（带车）
python3 tools/preflight.py --car 192.168.4.1

# 只看链路，不进 ROS（--v 是 mm/s，范围 -600 到 600）
python3 tools/check_link.py --car 192.168.4.1 --v 0

# 烧固件
cd firmware/esp32s3_diffcar && pio run -t upload

# 看串口
pio device monitor -b 115200

# 编译工作空间
cd ros2_ws && colcon build --symlink-install && source install/setup.bash

# 先跑图传和网桥，手动发速度
ros2 launch diffcar_bringup manual.launch.py car_ip:=192.168.4.1
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}}"

# 跑整套
ros2 launch diffcar_bringup bringup.launch.py car_ip:=192.168.4.1 use_rviz:=true
```

---

## 四、报错对照表

| 你看到的 | 最可能的原因 | 做什么 |
|---|---|---|
| PlatformIO 报找不到 `esp_camera.h` | 依赖没拉下来 | `pio pkg update`，或删掉 `.pio` 目录重新编译 |
| 串口打印 `camera init failed` | 不是 N16R8，或 `memory_type` 写错 | 确认型号里有 N16R8；`platformio.ini` 里必须是 `qio_opi` |
| 图像全黑或全绿 | 摄像头 FPC 排线插反 | 断电，按座子上的第 1 脚标记重插 |
| 串口有 IP，浏览器打不开 `/stream` | 电脑和车不在同一网段 | 先 `ping` 车 IP；不通就查电脑网卡是不是连的那台路由器 |
| 能看画面，但 `check_link.py` 说没收到遥测 | UDP 5006 被占，或车没收到控制帧 | 关掉 `esp32_bridge`，只用 check_link 单独跑 |
| `check_link.py` 通，`ros2 topic hz /camera/image_raw` 没数 | `car_ip` 参数写错 | `manual.launch.py car_ip:=` 后面必须是串口打印的那个 IP |
| 车一动就重启，串口重连 | 电机和 ESP32 共用一个 5V | 电池 12V 分两路：一路进 TB6612 的 VM，一路进降压模块 |
| 车能走，但轮子方向反了 | 电机线或逻辑相序 | 只改一处：`config.h` 的 `MOTOR_L_INVERT` / `MOTOR_R_INVERT` |
| 编码器计数一直是 0 | 5V 信号直接进了 3.3V 输入，或 A/B 相序接反 | 查 74HC4050 或分压电阻；交换 A/B 两线试试 |
| 走不直，`/odom` 航向一直往一边漂 | 轮径没标定，或两侧编码器符号一致但实际反向 | 按教程 5.4 做 1 m 直行标定，算出真实轮径 |
| `colcon build` 报找不到包 | 环境没 source | 先 `source /opt/ros/humble/setup.bash` 再 build |
| `ros2 launch` 报 package not found | 没 source 工作空间，或不在 `ros2_ws` 目录 | `source install/setup.bash`，确认当前在 `ros2_ws` |

---

## 五、算毕业的标准

按顺序全过，才算这套台架搭成了：

- [ ] `preflight.py` 无 FAIL
- [ ] `/stream` 帧率不低于 12 fps
- [ ] 直行 1 m，误差在 10% 以内
- [ ] `/odom` 走一圈回到起点，闭合误差在 15 cm 以内
- [ ] 推着车走，rviz 里箭头跟着转且方向一致
- [ ] 巡线偏差峰值小于 5 cm
- [ ] 看到限速牌，状态从 CRUISE 跳到 SLOW
- [ ] 前方 28 cm 内能停住

前四条过不了就别碰算法。这是经验，不是规矩。

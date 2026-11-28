> 当前 r8：ROS `/cmd_vel` 已接入编码器轮速闭环（轮径 48 mm、轮距 126 mm）。
> 下文 r4～r7 的开环 ROS 说明是历史行为；以文末 r8 说明为准。UART PWM 调试仍为开环。

> r7 新增 UART 单轮 RPM 闭环调试，详见文末“第一步：编码器速度闭环”。
> 原有 ROS `/cmd_vel` 和 `pwm` 入口仍是开环；下文旧版开环说明仅适用于这些入口。

# ESP32-S3 双轮 PWM 开环小车

硬件为 ESP32-S3、TB6612FNG、两台 MG310 电机和前方万向支撑轮。沿用原理图引脚；MPU6050 仅发布原始测量，不使用 PID 或自平衡。支持 ROS 2 Jazzy 通过 USB 串口 micro-ROS 下发运动指令，以及本地串口 PWM 调试。电机保持开环，编码器仅显示计数和实测转速，不调整输出，也不因编码器无信号而停止。

用户提供的参数：轮径 48 mm、减速比 1:20、额定电压 7.4V、额定转速 400±13% RPM、额定电流 ≤500mA、堵转电流 ≤2A。车体尺寸 147.5×144 mm。开环控制不需要轮距。

编码器每电机轴转 13 个周期，输出轴每转为 13×20=260 个周期。固件统计 AB 两相所有边沿，因此每输出轴转为 **1040 个计数**，不是 260。参数集中在 `include/robot_config.h`；实测转一圈可进一步核对计数。

## 接线

引脚逐项核对自 `SCH_Schematic1_2026-09-01.pdf`。默认把 U8/A 路安装在左轮、U9/B 路安装在右轮；原理图本身未规定左右。

| 信号 | 左轮 A 路 / U8 | 右轮 B 路 / U9 |
| --- | --- | --- |
| PWM | GPIO14 / PWMA | GPIO17 / PWMB |
| IN1 | GPIO15 / AIN1 | GPIO18 / BIN1 |
| IN2 | GPIO16 / AIN2 | GPIO21 / BIN2 |
| 编码器 A（接口第 3 脚） | GPIO6 | GPIO12 |
| 编码器 B（接口第 4 脚） | GPIO7 | GPIO13 |
| 电机接口第 1 / 6 脚 | AO1 / AO2 | BO1 / BO2 |
| 电机接口第 2 / 5 脚 | GND / 编码器 +5V | GND / 编码器 +5V |

共用 STBY 为 GPIO47，VM 原图为 12V，所有信号共地。电机实际额定电压须与 VM 相符。不要把电机电源接入 ESP32 GPIO。

**原图中有两项需要实物核对的电平问题：**

- TB6612 的 VCC 原图接 5V，但数据手册要求控制高电平至少为 `0.7 × VCC`，5V 时就是 3.5V，ESP32 的 3.3V 输出不保证满足。建议将 TB6612 **逻辑 VCC 改为 3.3V**（VM 电机供电保持独立），或者采用合适的电平转换。确认模块上的 VCC 没有与其他 5V 电源硬连后再改线。
- 编码器原图由 5V 供电，不能据此判断 AB 输出类型。若 AB 为 5V 推挽输出，须降为 3.3V 电平再接 GPIO；若为开集电极输出，则确认上拉接到 3.3V，并排除模块内已有的 5V 上拉。软件 `INPUT_PULLUP` 不能把 5V 信号转换成 3.3V。

依据：[Toshiba TB6612FNG 数据手册](https://toshiba.semicon-storage.com/info/datasheet_en_20141001.pdf?did=10660)、[Espressif ESP32-S3 数据手册](https://documentation.espressif.com/esp32_s3_datasheet_en.pdf)。


电机规格图片明确标注 **7.4V**，原理图的 VM 标注为 12V；实际供电应按该电机额定电压选择，不能因为沿用原理图就默认这台电机可用 12V。PWM 限幅不是电源稳压。编码器图片标注供电支持 3.3–5V，且自带上拉整形；若按原图用 5V 供电，仍应核对实际 AB 高电平。

## 编译和使用

保留原工程板型 `esp32-s3-devkitm-1`，平台锁定 espressif32 6.11.0。使用 PlatformIO 终端：

```powershell
pio run
pio run --target upload --upload-port COM5
pio device monitor --port COM5 --baud 115200
```

COM5 为示例，替换成实际端口。**烧录和串口监视器都用板载 USB 转串口口**（UART0），原生 USB 口留给 Linux 跑 Agent；两个口在 Windows 上是两个 COM，插错口会看不到日志。上电保持停止。

## 两条 USB 通道的分工

ESP32-S3-DevKitC-1 有两个 USB 口，本工程各用一路，互不冲突：

| 物理口 | 芯片内对象 | 用途 | 另一端 |
| --- | --- | --- | --- |
| **USB**（原生 USB-OTG，硬件 CDC） | `Serial` | **micro-ROS 串口 Agent**，跑 XRCE-DDS 帧 | Linux 电脑，`/dev/ttyACM0` |
| **UART**（板载 USB 转串口桥） | `Serial0` | **命令协议与调试日志**，115200 | Windows 开发机，COM 口 |

对应 `platformio.ini` 中的 `ARDUINO_USB_CDC_ON_BOOT=1`：开了这个宏 `Serial` 才是原生 USB CDC，否则 `Serial` 是 UART0、与命令协议抢同一个口。

因此两条线的分工是硬性的：**Windows 端用板载 USB 转串口口看日志、发 `w/s/a/d`；Linux 端用原生 USB 口接 micro-ROS Agent。** 串口监视器和 micro-ROS Agent 不要打开同一个端口（Windows 的 COM 口独占）。

串口 115200，每行一条指令，以 LF 或 CRLF 结束：

| 指令 | 动作 |
| --- | --- |
| `w` | 前进：左右 PWM 均为 80 |
| `s` | 后退：左右 PWM 均为 -80 |
| `a` | 原地左转：左 -80、右 80 |
| `d` | 原地右转：左 80、右 -80 |
| `x` 或 `stop` | 关闭 STBY，滑行停止 |
| `pwm 80 0` | 左轮 PWM 80、右轮停止 |
| `pwm 0 80` | 左轮停止、右轮 PWM 80 |
| `pwm 80 100` | 独立设置两轮 PWM |
| `status` | 显示模式、故障、累计计数、计数/秒、目标 PWM、实际 PWM、RPM |
| `stream 1` / `stream 0` | 开启 / 关闭每秒 5 次状态输出 |
| `clear` | 停止并清除控制超时故障，不自动启动 |
| `help` | 指令帮助 |
| `version` | 显示固件版本和实际生效的电机方向配置 |

保留实车右轮反向修正 `MOTOR_SIGN = {1, -1}`。重新上传后发送 `version`，应看到 `firmware=pwm-r6-usbserial-imu-cal-jazzy motor_sign=1,-1`；仅编译不会更新板上程序。若方向仍不对，分别发送 `pwm 80 0` 和 `pwm 0 80`，核对实际转动的是哪侧车轮以及方向。

默认 PWM 上限 ±180（满量程 255），超限时左右同比例缩放。快捷键幅度可修改 `JOG_PWM`。串口不提供 `ticks`、`rpm`、`cmd_vel`、`zero` 指令；ROS `/cmd_vel` 话题另见下文。RPM 仅作为串口观测数据，没有发布里程计。PWM 数值不是转速，开环下负载和电池电压变化会使转速变化，两轮相同 PWM 也不保证走直线。

运动指令需每 100 ms 刷新，500 ms 未刷新自动停车；手动发送一次最多运行约 0.5 秒。`status` 不刷新运动超时。正反切换插入 20 ms 零输出周期。控制循环超过 100 ms 会停机并锁定故障，使用 `clear` 清除。没有电流或堵转保护检测。

## 定时运动脚本

关闭串口监视器后执行，脚本自动每 100 ms 重发，时间到或 Ctrl+C 后发送停止：

```powershell
python -m pip install pyserial
python tools/drive.py --port COM5 --command "pwm 80 0" --seconds 0.3
python tools/drive.py --port COM5 --command "pwm 0 80" --seconds 0.3
python tools/drive.py --port COM5 --command "w" --seconds 2
python tools/drive.py --port COM5 --command "a" --seconds 1
```

默认指令为 `pwm 80 80`，默认持续 0.3 秒，最大 30 秒。初次架空车轮分别试转：正 PWM 应推动对应车轮向车体前进方向旋转；若相反，修改配置中对应 `MOTOR_SIGN` 为 -1。若编码器显示符号相反，独立修改 `ENCODER_SIGN`，它不会改变电机转向。若低 PWM 无法起转，可逐步增加 `pwm` 数值。

## 验证

`test/host/test_motion.cpp` 用 GPIO、串口、时钟桩运行实际固件代码，验证 PWM 不受编码器读数影响、四个方向、单轮控制、限幅、反转间隔、500 ms 失联停车、控制超时故障、非法指令、计数与时钟回绕及 RPM 换算。

在 Visual Studio x64 Native Tools 命令提示符下执行：

```bat
cl /nologo /EHsc /std:c++14 /Itest\host /Iinclude test\host\test_motion.cpp /Fo.pio\test_motion.obj /Fe.pio\test_motion.exe
.pio\test_motion.exe
```

固件为 `.pio/build/esp32-s3-devkitm-1/firmware.bin`。编译和主机测试不能代替烧录后的实际转向、接线与供电验证。

## ROS 2 Jazzy / USB 串口 Agent

micro-ROS 走原生 USB CDC 串口传输，`MICRO_ROS_DOMAIN_ID=0`、波特率 `MICRO_ROS_SERIAL_BAUD=115200`（CDC 设备上波特率实际被忽略，仅作占位）。不再需要 Wi-Fi、IP 或 UDP 端口配置。

依赖固定为官方 `micro_ros_arduino v2.0.8-jazzy`。Windows 下使用 `tools/link_microros.py` 显式链接发布包中的 `src/esp32/libmicroros.a`：该版本的官方生成脚本对 ESP32 和 ESP32-S3 使用相同的工具链配置和 colcon 配置。适配范围为本工程固定的 Arduino 2.0.17 / espressif32 6.11.0；升级平台后需重新验证。官方另提供面向 PlatformIO 的源码构建方案，见 [micro_ros_platformio](https://github.com/micro-ROS/micro_ros_platformio)。当前选择预编译包以支持这台 Windows 开发机；首次编译需要联网下载依赖。

串口传输与 UDP 传输有两处关键差别，本工程已在 `src/ros_agent.cpp` 里处理：

- **framing 必须打开**（`rmw_uros_set_custom_transport(true, ...)`）。UDP 是数据报，XRCE 帧自带长度；串口是字节流，必须靠 XRCE framing 定界。
- **不能在传输关闭时调用 `Serial.end()`**。Arduino-ESP32 的 `HWCDC::end()` 会 deinit USB 外设、释放中断和缓冲区，Linux 端的 `/dev/ttyACM0` 会直接消失，正在运行的 Agent 会话随之崩溃。本工程自写 transport，`open`/`close` 均为空操作，CDC 只在 `rosAgentBegin()` 里初始化一次。

上位机包 `D:/car/Raspberry-Pi-5_ROS2-Car/src/tb6612_car_ros2` 已修改键盘入口和 10 Hz 指令刷新逻辑。将更新后的包同步到 ROS 工作区，在工作区根目录执行（假设该目录是 `~/car_ws`）：

```bash
cd ~/car_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select tb6612_car_ros2 --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=0
ros2 launch tb6612_car_ros2 car_bringup.launch.py transport:=serial
```

也可以不带 launch，单独启动串口 Agent（Linux 端，先插好原生 USB 口）：

```bash
ros2 run micro_ros_agent micro_ros_agent serial --port /dev/ttyACM0 --baud 115200
```

`/dev/ttyACM0` 以 `dmesg | tail` 或 `ls /dev/ttyACM*` 为准；若提示权限不足，用 udev 规则或临时 `sudo chmod a+rw /dev/ttyACM0`。不要同时运行 launch 和独立 Agent（会争抢同一个串口）。

第二个终端：

```bash
cd ~/car_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0
ros2 run tb6612_car_ros2 keyboard_teleop
```

ROS 键盘布局：**w 前进、x 后退、a 左转、d 右转、s/空格停止**，与本地串口的 s/x 含义不同。持续按方向键移动；最后一次方向按键后默认 0.6 秒清零，可用 `--ros-args -p key_timeout:=0.8` 调整。Ctrl-C 退出时发送零指令。

ESP32 节点名 `/tb6612_base_node`，订阅 `/cmd_vel`、类型 `geometry_msgs/msg/Twist`、Best Effort/Volatile/Keep Last 1（兼容上位机默认 Reliable 发布者）。只使用 `linear.x` 和 `angular.z`：

```text
left_pwm  = linear.x * LINEAR_PWM_GAIN - angular.z * ANGULAR_PWM_GAIN
right_pwm = linear.x * LINEAR_PWM_GAIN + angular.z * ANGULAR_PWM_GAIN
```

默认 `linear.x=0.15` 对应 PWM 80/80，`angular.z=0.8` 对应 PWM -80/80。增益在 `robot_config.h` 中修改；这是开环映射，不是经过校准的车速或转速控制。没有 PID，IMU 仅用于观测，不参与电机控制，也不需要轮距。编码器仍只在串口显示。

USB 串口连接和 ROS executor 在独立 FreeRTOS 任务中执行；控制循环不等待 Agent。失去 Agent 时停止 ROS 驱动的运动，断线自动重连，重连不会重放旧指令。500 ms 收不到新指令仍会停车。串口和 ROS 都能控制，最新运动指令生效；串口试车前退出 ROS 遥控节点，避免周期性 ROS 指令覆盖手动操作。串口 `stop` 不是锁定急停。

检查连接：

```bash
ros2 node list
ros2 topic info /cmd_vel -v
```

Windows 端串口应出现 `ROS connected: /tb6612_base_node (USB serial agent)`；`status` 显示 `ros=connected` 及当前控制来源。如果串口没有这条日志，检查 Linux 端是否已启动 Agent、原生 USB 口是否插好（插错口会落到板载 USB 转串口口上），以及 `/dev/ttyACM0` 的权限。节点存在但收不到命令时检查两端 `ROS_DOMAIN_ID` 是否一致。

> 提示：如果日志里反复出现 `ROS disconnected; waiting for agent`，说明会话内的 ping 没能按时拿到应答。串口上往返时间不到 1 ms，若仍发生，通常是 Agent 侧未运行或未打开串口，而不是链路问题。

新增主机测试覆盖 Twist 映射、断线停车、丢弃过期命令、重连不自动恢复、非法浮点数以及键盘心跳/松键超时。运行 `python -m unittest discover -s test -p test_pi_teleop.py -v` 检查实际树莓派 Python 源码（用 ROS/终端桩，无需本机安装 ROS）。尚需在实际 Wi-Fi 网络上完成两端联调。

## U7 MPU6050 /imu/data_raw

原理图 U7：VCC=3.3V、GND 共地、SDA=GPIO10、SCL=GPIO11、INT=GPIO1。
驱动轮询数据就绪状态，不使用 INT 中断。自动探测 0x68/0x69 并检查 WHO_AM_I。
原图 ADD 未接出：确认模块自带 AD0 上/下拉，若没有需固定电平；SDA/SCL 的上拉应接 3.3V。

`src/mpu6050.cpp` 使用 Arduino Wire，不增加第三方传感器库。
配置为 ±2g、±250°/s、50 Hz 采样，目标约 50 Hz 发布（受串口/Agent 调度影响）。
节点 `/tb6612_base_node` 发布 `/imu/data_raw`，类型 `sensor_msgs/msg/Imu`，
QoS 为 Best Effort / Volatile / Keep Last 1，frame_id 为 `imu_link`。
加速度单位 m/s²（包含重力）、角速度 rad/s；轴方向是传感器原生坐标，默认零偏为 0，可用下述手动标定命令校准，
也未建立到车体的 TF。无姿态融合，orientation_covariance[0]=-1；其余协方差为 0 表示未知。
消息约定见 [ROS Imu 定义](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/Imu.msg)。

时间戳使用 Agent 同步的 epoch 时间，同步失败每 5 秒重试，成功前不发布 IMU。
传感器初始化/读取失败会暂停发布并每 2 秒重试；日志走 UART0，不混入 USB micro-ROS 数据。
I2C 和 ROS 发布在 ROS 任务中运行，不改变电机控制和 500 ms 指令看门狗。

本次必须重新编译并烧录 **ESP32 固件**；仅升级树莓派 1.ver 不会更新 ESP32。
树莓派现有 serial Agent 可直接转发标准 Imu 消息，无需增加驱动进程。
后台 Agent 已运行时不要再运行 carctl bringup 启动第二个 Agent。
在树莓派新终端中验证：

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0
ros2 topic echo /imu/data_raw --qos-reliability best_effort
# 另一终端使用相同环境
ros2 topic hz /imu/data_raw
```

静止时角速度接近 0，加速度向量模长接近 9.81 m/s²；转动模块时对应轴读数变化。
无数据时先看 UART0 是否出现 `MPU6050 ready` 和 `ROS connected`；
`MPU6050 unavailable` 检查供电/接线/AD0；`IMU waiting for Agent time sync` 检查 Agent 会话。

主机驱动测试（I2C 桩，不替代实物验证）：

```bash
g++ -std=c++11 -Wall -Wextra -Werror -Itest/imu_host -Iinclude src/mpu6050.cpp test/imu_host/test_mpu6050.cpp -o /tmp/test_mpu6050
/tmp/test_mpu6050
```

### IMU 无数据诊断

固件 `pwm-r5-usbserial-imu-diag1-jazzy` 在 Agent 已连接时，每 5 秒向 UART0
打印 `IMU diag`。计数从启动开始累计，不因 Agent 重连清零：

- `sensor=1`：传感器已初始化；`clock=1`：Agent 时间同步成功。
- `samples`：成功读取的样本数；`not_ready`：轮询时尚无新数据的次数。
- `read_errors`：I2C 读取错误次数。
- `publish_ok`：本地 `rcl_publish` 成功次数，不能证明树莓派订阅者已经收到。
- `publish_errors`：本地发布失败次数。

比较连续两行：只有 `not_ready` 增长则检查传感器数据就绪；`samples` 增长但
`clock=0` 则检查时间同步；`publish_ok` 增长而树莓派无输出，则继续检查 Agent
转发与 DDS 数据传输。诊断仅增加日志，不发送运动指令。

## 静止陀螺仪零偏标定（r6）

本功能只校准角速度零偏，不校准加速度、不扣除重力、不计算姿态。
重新编译并烧录 ESP32，`version` 应显示 `pwm-r6-usbserial-imu-cal-jazzy`。
标定通过 **UART0 调试口、115200、每行换行** 下发，不要向原生 USB Agent 口发送文字。
保持树莓派 Agent 连接，退出键盘/网页控制。把小车放在稳定台面上，先通电稳定片刻，
整个采样期间不触碰、不转动小车。

依次发送（等待前一条操作完成）：

```text
imu calibrate
```

程序立即关闭电机输出并锁定运动指令，等待 2 秒稳定，再采集约 10 秒数据。
期间暂停 `/imu/data_raw` 发布，但 Agent 保持连接。成功日志：

```text
IMU calibration OK: saved; motors locked until clear
IMU bias: saved=1 busy=0 samples=... rad/s=...,...,...
```

此时自动恢复 IMU 发布，发布的角速度 = 原始角速度 - 已保存零偏。
零偏用 [ESP32 Preferences/NVS](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/preferences.html)
单个版本化记录保存，命名空间 `car-imu`、键 `gyro-v1`；重启加载，擦除 NVS 会丢失。
**成功、失败或取消后电机都保持锁定**，检查完毕后单独发送 `clear` 解锁。
`clear` 本身不会驱动电机，但解锁后新到的 ROS/串口运动指令可以驱动，因此先退出遥控发布程序。

| UART 命令 | 用途 |
| --- | --- |
| `imu calibrate` | 启动静止标定，采样原始数据，不叠加旧零偏 |
| `imu status` | 查看当前保存状态、忙状态、样本数及三轴零偏（rad/s） |
| `imu cancel` | 放弃本次标定，保留旧零偏，保持运动锁定 |
| `imu clear` | 将三轴零偏归零并保存，同时停车锁定；标定中拒绝此命令 |
| `clear` | 标定结束后解除运动锁定及原有控制故障；标定中拒绝解锁 |

晃动判断使用采样方差及幅值检查：角速度各轴标准差不超过 0.01 rad/s、
加速度各轴标准差不超过 0.15 m/s²；原始角速度每轴绝对值不超过 0.2 rad/s，
加速度模长在 8～12 m/s²。10 秒内至少 450 帧，帧间隔不超过 500 ms，
整体超过 15 秒无结果则失败。读取错误、Agent 断连和存储失败也会保留旧零偏。
这些检查不能排除所有缓慢匀速转动，不能代替人为保证车辆静止。

标定后在树莓派查看 `/imu/data_raw`：静止三轴角速度应接近 0（仍会有噪声和温漂），
加速度仍包含重力，当前约 10.15 m/s² 的模长不会被本功能修正。
可重启 ESP32 后发送 `imu status`，确认加载的零偏与标定结果一致。

验证命令（Linux 主机，不驱动实物）：

```bash
g++ -std=c++11 -Wall -Wextra -Werror -Itest/imu_host -Iinclude src/imu_calibration.cpp test/imu_host/test_calibration.cpp -o /tmp/test_calibration
/tmp/test_calibration
g++ -std=c++11 -Wall -Wextra -Werror -Itest/motor_cal_host -Iinclude test/motor_cal_host/test_motor_lock.cpp -o /tmp/test_motor_lock
/tmp/test_motor_lock
```

## 第一步：编码器速度闭环（r7）

固件版本 `speed-r7-usbserial-imu-cal-jazzy`。本阶段增加 UART 命令
`speed LEFT RIGHT`，单位为轮子输出轴 RPM，正值对应车体向前。
左右轮各有一个 PI 调节器（20 ms 控制、60 ms 反馈低通、100 RPM/s 目标斜坡），
前馈 0.7 PWM/RPM、P=0.6 PWM/RPM、I=0.8 PWM/(RPM·s)，包含积分抗饱和。
参数位于 `include/wheel_speed.h`，是初始调试值，需要实车调整。
暂限 ±120 RPM、PWM ±100；零速目标关闭对应轮输出，不做主动反向制动。

现有 `pwm`、w/s/a/d 和 ROS 控制仍采用原开环方式；本阶段不猜测轮距，
暂不把 `/cmd_vel` 映射到轮速，也不接入 IMU 转弯反馈或里程计。
速度模式运行时丢弃 ROS 运动指令，停止/超时后恢复原命令处理，所以试车前须退出遥控发布者。

### 实车验证顺序

1. 烧录新 ESP32 固件。架空驱动轮、退出键盘和网页遥控，Agent 可以保留。
2. 先用原 PWM 命令分别验证左右轮：正 PWM 应使对应轮向车体前进方向转动，
   同时该轮 `rpm` 应为正。若方向正确但 RPM 为负，修改该轮 `ENCODER_SIGN`，
   不要为修正编码器符号改 `MOTOR_SIGN`。左右输出轴每转 1040 计数也需实测核对。
3. 两轮都核对后，再分别试 `speed 30 0`、`speed 0 30`，最后 `speed 30 30`。

命令必须每 100 ms 重发；手动只发一次会在 500 ms 后停车。
关闭 UART 串口监视器后，可使用现有工具自动重发、输出状态并在结束时停车：

```bash
# 在 ESP32 工程目录；COM5 替换为 UART 调试口，不是 Agent 的原生 USB 口
python tools/drive.py --port COM5 --command "pwm 80 0" --seconds 0.3
python tools/drive.py --port COM5 --command "pwm 0 80" --seconds 0.3
# 完成方向检查后，逐条执行以下命令
python tools/drive.py --port COM5 --command "speed 30 0" --seconds 3
python tools/drive.py --port COM5 --command "speed 0 30" --seconds 3
python tools/drive.py --port COM5 --command "speed 30 30" --seconds 3
```

状态中 `mode=speed_rpm`，`target` 是目标 RPM，`rpm` 为当周期原始转速，
`filtered_rpm` 为用于控制的滤波转速，`pwm` 为实际调节输出。
先观察稳态 `filtered_rpm` 是否接近目标、有无明显振荡，再决定参数调整。
20 ms 窗口会使原始 RPM 有计数量化波动，不能凭一帧判定稳速精度。

PWM 幅度至少 25 时连续 800 ms 无编码器计数，会锁定 `encoder_no_feedback`；
斜坡目标幅度至少 10 RPM 时连续 200 ms 反向反馈，会锁定 `encoder_direction`。
故障时两轮停止，排查接线/符号/卡滞后手动 `clear`。这是反馈异常保护，不是电流或过载检测。
反转保留零输出间隔，退出/切换模式清除积分；IMU 标定仍优先停车锁定。

主机测试（不会驱动硬件）：

```bash
g++ -std=c++11 -Wall -Wextra -Werror -Itest/motor_cal_host -Iinclude test/motor_cal_host/test_speed.cpp -o /tmp/test_speed
/tmp/test_speed
```

通过本阶段实车验证后，下一步测量左右轮中心距，再接入 ROS 差速运动学及 IMU 转弯反馈。

### r7a 编码器方向修正

实车日志中正 PWM 80：左轮约 -187.50 RPM、右轮约 +207.69 RPM。
因此编码器符号改为 `ENCODER_SIGN={-1,1}`，电机符号保持 `{1,-1}`。
版本为 `speed-r7a-usbserial-imu-cal-jazzy`，`version` 同时输出 motor_sign 和 encoder_sign。
烧录后仍须先逐轮确认正 PWM 对应物理向前和正 RPM，再执行闭环测试。
这些空载转速读数不代表已验证每转计数或实际车速，前馈/PI 参数仍需实车调试。

## ROS 轮速闭环（r8）

版本 `speed-r8-ros-closed-loop-jazzy`。采用轮径 0.048 m、轮距 0.126 m
（两轮胎中心平面距离，非 108 mm 内侧间隙）、1040 计数/圈。
参数集中在 `include/robot_config.h`。手动单圈测量左 1051、右 1054，
暂不以单次对齐误差替换 1040，精度可后续多圈核对。

ROS `/cmd_vel` 的 linear.x（m/s）和 angular.z（rad/s）经差速运动学变为目标 RPM：

```text
left_rpm  = (linear.x - angular.z * 0.126 / 2) * 60 / (pi * 0.048)
right_rpm = (linear.x + angular.z * 0.126 / 2) * 60 / (pi * 0.048)
```

再由已验证的左右轮 PI 控制器调节 PWM。轮速超 ±120 RPM 时左右同比例缩小，
保持目标曲率；PWM 仍限 ±100。零 Twist 关闭输出；500 ms 无新指令或 Agent
断连停车，异常编码器反馈锁定故障，标定期间锁定运动。IMU 仍只发布数据，未加入转弯反馈。
UART `speed` 测试运行时优先占用控制，直到停车/超时；UART `pwm` 和快捷键保留开环功能。

### 树莓派架空测试

烧录 ESP32 r8（树莓派应用不需重新编译），确认版本后，退出键盘/网页遥控。
后台 Agent 保持运行，不要再启动第二个 Agent。UART 发送 `stream 1` 观察，
必要时检查故障原因后 `clear` 解锁。保持驱动轮架空。

```bash
sudo systemctl stop tb6612-car-web.service
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0
# 已安装项目 DDS 配置的设备加载此文件
export FASTDDS_DEFAULT_PROFILES_FILE=/work/app/daemon/fastdds_udp.xml
export FASTRTPS_DEFAULT_PROFILES_FILE="$FASTDDS_DEFAULT_PROFILES_FILE"
# 逐条执行；每条结束等待车轮停止再执行下一条
# 前进：目标约 29.84, 29.84 RPM
timeout -s INT 5s ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.075}, angular: {z: 0.0}}'
# 后退：约 -29.84, -29.84 RPM
timeout -s INT 5s ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: -0.075}, angular: {z: 0.0}}'
# 左转：约 -20.05, 20.05 RPM
timeout -s INT 5s ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0}, angular: {z: 0.8}}'
# 右转：约 20.05, -20.05 RPM
timeout -s INT 5s ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0}, angular: {z: -0.8}}'
```

timeout 包含 ROS 进程启动/发现时间，不保证运动恰好 5 秒；结束返回 124 属正常超时退出。
发布停止后由 ESP32 500 ms 指令看门狗关闭输出，车轮仍可能惯性滑行。
验证 `owner=ros mode=speed_rpm`、目标/实际轮速、物理转向以及超时停车。
若尚未部署 DDS XML，请先解决普通用户与 Agent 的通信，不能使用不存在的配置路径。
架空测试通过后再做低速落地验证，此阶段不承诺精确直线、距离或转角。

新增主机回归：

```bash
g++ -std=c++11 -Wall -Wextra -Werror -Itest/motor_cal_host -Iinclude test/motor_cal_host/test_ros_speed.cpp -o /tmp/test_ros_speed
/tmp/test_ros_speed
```

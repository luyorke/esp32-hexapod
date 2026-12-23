# RISC-V 六足机器人控制系统

这台六足机器人有 18 个关节。走平地时，六条腿需要轮流支撑和迈步。走上斜坡后，即使每条腿都准确执行了同一套动作，机身也会随坡面倾斜。

这项本科毕业设计采用两颗 RISC-V 芯片协同控制。**ESP32-C6 解算机身姿态，ESP32-C5 规划六条腿的步态。** 开启闭环补偿后，C6 通过 UART 以 50 Hz 回传姿态。C5 每 20 ms 根据反馈修正足端位置，再求解 18 个舵机的目标角度。

| 整机与机载屏幕 | 15° 斜坡 · 关闭姿态补偿 | 15° 斜坡 · 开启姿态补偿 |
| :---: | :---: | :---: |
| [<img src="media/hexapod.gif" width="194" alt="整机俯视和机载仪表盘特写">](https://github.com/luyorke/esp32-hexapod/raw/refs/heads/main/media/hexapod.mp4) | <img src="media/leveling-off.png" width="225" alt="待机时关闭补偿，横滚角为正 8.1 度"> | <img src="media/leveling-on.png" width="225" alt="待机时开启补偿，横滚角为正 2.0 度"> |
| [下载 10.6 秒无声实拍](https://github.com/luyorke/esp32-hexapod/raw/refs/heads/main/media/hexapod.mp4) | 横滚角 **+8.1°** | 横滚角 **+2.0°** |

中、右两图来自同一次斜坡站立对照测试。机器人处于 `STANDBY`，仪表盘上的 `R` 表示机身横滚角。两个数值是拍照时的读数。左侧视频单独展示整机与仪表盘。

[运动控制固件](firmware/c5) · [姿态与显示固件](firmware/c6) · [步态仿真](#步态仿真) · [真机测试](#真机测试) · [双板接线](#双板连接) · [构建固件](#构建固件)

## 从一条腿到六条腿

### 足端能落在哪里

把每条腿看作一条三自由度机械臂。髋关节决定水平摆向，股关节和胫关节决定足端伸出多远、抬起多高。三段连杆的长度分别为 **32.0、43.8、90.1 mm**。

- 用标准 D-H 法建立正运动学模型，从三个关节角计算足端坐标。逆向求解时，先确定髋关节的方向，再在腿所在的竖直平面内求解另外两个关节角。
- 在 MATLAB Robotics Toolbox 中对 5 组关节角做[正解、逆解、再正解的回代检查](media/kinematics-check.png)，比较两次计算的足端位置。随后将六条腿的局部坐标统一到机身坐标系，检查整机站姿。
- 对关节角做蒙特卡洛采样，将所有可达点投影到地面。下图右侧可以看到相邻腿的活动区域有重叠。为减少干涉，规划时将髋关节限制在 ±45°，股关节和胫关节各限制在 ±60°。

| 单腿足端可达范围与三视图 | 六条腿在机身坐标系下的地面投影 |
| :---: | :---: |
| ![MATLAB 单腿工作空间及 XY、XZ、YZ 投影](media/single-leg-workspace.png) | ![六腿可达区域相交，机身位于图中央](media/six-leg-workspace.png) |

### 哪三条腿先迈步

采用交替三角步态。右前、右后和左中腿组成 A 组（0、2、4），右中、左后和左前腿组成 B 组（1、3、5）。前半周期 A 组抬腿向前摆，B 组贴地向后推。后半周期两组交换任务。

为比较预设轨迹和实时生成轨迹的效果，我实现了两套步态引擎。两者共用[单腿逆运动学](firmware/c5/src/leg.cpp)和[舵机驱动](firmware/c5/src/servo.cpp)，可以从网页切换。

| | [离线轨迹表](firmware/c5/src/generated/movement_table.h) | [Hopf 振荡器网络](firmware/c5/src/cpg_movement.cpp) |
| --- | --- | --- |
| 如何确定节拍 | 用 Python 离线采样一个周期，C5 按帧读取 | 每条腿对应一个振荡器，以显式欧拉法更新状态。同组同相，两组相差 180° |
| 如何生成动作 | 行走用六足各自的三维偏移，机身旋转和扭转用 4 × 4 变换矩阵 | 中枢模式发生器（CPG）用相位决定抬腿和落脚时机，用步幅向量决定运动方向 |
| 如何改变动作 | 调整播放节拍或切换预先生成的轨迹 | 运行时调整频率、步幅和方向，保留六条腿之间的相位关系 |

以左转为例，六条腿仍按原来的两组交替支撑。控制器根据每条腿相对机身中心的位置，分别计算沿转动方向的切向步幅。这样就能复用前进时的振荡器网络。

## 步态仿真

按连杆尺寸、关节限位和安装位置建立 URDF 模型，在 PyBullet 中用键盘切换动作。重点观察两组腿是否交替支撑、足端轨迹是否连续，以及机身运动方向是否符合指令。

| 前进 | 后退 | 左转 | 右转 |
| :---: | :---: | :---: | :---: |
| ![前进仿真](media/forward.gif) | ![后退仿真](media/backward.gif) | ![左转仿真](media/turn-left.gif) | ![右转仿真](media/turn-right.gif) |
| **左移** | **右移** | **攀爬步态** | **大步前进** |
| ![左移仿真](media/shift-left.gif) | ![右移仿真](media/shift-right.gif) | ![平面上高抬腿动作仿真](media/high-step.gif) | ![大步前进仿真](media/long-stride.gif) |

这 8 段动图取自毕业答辩。攀爬一栏展示的是平面上的抬腿轨迹。比较两种步态时，离散表在部分帧之间能看到轻微抖动，CPG 生成的足端轨迹过渡更平滑。

## 机身倾斜时如何调平

**感知。** ESP32-C6（ESP-IDF）以 100 Hz 读取 QMI8658A 六轴 IMU。[Madgwick 姿态解算](firmware/c6/components/imu_ahrs)用陀螺仪预测姿态变化，再用加速度计测得的重力方向修正漂移。启用回传后，C6 每两次更新向 C5 发送一帧数据，包含横滚角、俯仰角、偏航角速度和三轴线性加速度。

**补偿。** ESP32-C5（PlatformIO / Arduino）在 20 ms 运动周期内读取最新姿态，以水平姿态为目标。PI 控制器按当前倾角和持续累积的偏差修正足端目标。

- 机身前后倾斜时，改变前后腿的相对支撑高度。左右倾斜时，改变两侧腿的相对支撑高度。
- 根据俯仰和横滚的偏差调整整体高度。对偏航角速度施加阻尼，减小直行时的意外转向。
- 在站立自调平模式下，即使没有迈步指令，控制器也会随倾角变化调整腿部姿态。首页两张对照图记录了这个过程。

俯仰、横滚、高度和偏航阻尼四项增益可以在运行时通过 JSON 指令调节，便于在同一坡面比较不同参数下的姿态响应。

**执行。** C5 将修正后的六个足端目标换算为关节角，叠加各舵机的零位偏移，再经两块 PCA9685 输出 18 路 50 Hz PWM 信号。

## 真机测试

| 测试条件 | 观察结果 |
| --- | --- |
| 静置机身，IMU 采样 100 Hz，Madgwick 增益 β 取 0.08 | 横滚和俯仰估计值的静态波动在 ±0.5° 以内 |
| 平地上分别使用两种步态，测试前后行走、左右转向和横移 | 两种方式均完成上述动作。前进和后退时，将速度参数从 0.5 调到 1.0，步频随之提高 |
| 15° 坡面，分别关闭和开启默认增益的 IMU 补偿 | 关闭时机器人明显向下坡方向偏移，开启后机身更平稳，行进方向偏差减小 |
| 断开 C6 的 TX 信号线，再接回 | C5 约 2 秒后判定断连，恢复接线后约 1 秒重新识别连接 |

测试条件与观察结果摘自毕业设计论文第 4.5 节及第 5 章。静态波动描述读数的稳定性，斜坡行走结果来自现场观察。

## 双板通信与在线校准

### 同一条串口传两种数据

运动指令需要便于调试，姿态数据则每秒传输 50 次。为减少高频数据的字符串解析开销，板间 UART 混合传输两类帧，由[接收状态机](firmware/c5/src/serial_protocol.cpp)根据起始标记区分。

| 帧类型 | 格式 | 用途 |
| --- | --- | --- |
| 文本指令 | 以 `$` 开头，换行结束的 JSON | 设置步态、速度、动作序列和姿态补偿增益 |
| 二进制数据 | `AA 55`、类型、载荷长度、载荷、CRC-16/Modbus | 50 Hz 姿态回传（28 字节载荷）、状态上报、双向 1 Hz 心跳 |

[板间通信组件](firmware/c6/components/cerebellum_protocol)独立维护心跳。即使停止姿态数据流，两块板也可以继续判断对方是否在线。

### 舵机零位校准与遥控

舵盘装配时的零位误差会让两条腿在相同目标角度下伸到不同位置。为此，控制器为每个关节单独保存偏移量。连接 C5 热点后，用手机或电脑浏览器打开控制页即可操作。

| [运动控制](firmware/c5/data/web_controller.html) | [18 路舵机校准](firmware/c5/data/calibration.html) |
| :---: | :---: |
| ![网页端的速度、步态引擎和方向选择](media/controller.png) | ![按照六条腿和三个关节逐项微调零位](media/calibration.png) |

1. 打开 `/calibration`，让舵机回到基准姿态，按腿和关节逐个调节零位。保存后，偏移量写入 LittleFS 的 `/calibration.json`，下次上电时自动加载。
2. 通过 `/cmd` WebSocket 发送运动指令，在控制页切换连续步态与离散表。可在 [`/planner` 动作规划页](firmware/c5/data/motion_planner.html)编排动作序列。
3. 在 [C6 触控屏](firmware/c6/components/lcd_display)查看姿态、串口连接、运动模式和速度。C5 对电池电压采样并做滑动平均，低电时触发保护和 LED 告警。低电保护开关等设置保存在 NVS 中。

## 双板连接

串口使用 115200 波特、8N1，两块板共地。接线以 [C5 引脚定义](firmware/c5/include/PinDefines.h) 为准。

| 信号方向 | ESP32-C5 · UART1 | ESP32-C6 · UART0 |
| --- | --- | --- |
| 姿态回传，C6 → C5 | GPIO4 RX | GPIO16 TX |
| 控制与状态，C5 → C6 | GPIO5 TX | GPIO17 RX |

C5 的 I²C 总线使用 GPIO3（SDA）和 GPIO2（SCL），两块 PCA9685 地址分别为 `0x40` 和 `0x41`。C6 通过 USB Serial/JTAG 输出调试日志，UART0 留给板间通信。

## 构建固件

两块板分别构建。下列命令从仓库根目录开始，C5 使用 PlatformIO 和 Arduino，C6 使用 ESP-IDF 6.0.1。仓库保留双板固件和网页资源，仿真场景与离线轨迹生成工具未随固件发布。

### ESP32-C5

先在 PowerShell 中复制本地配置模板。

```powershell
Copy-Item firmware/c5/include/ap_credentials.example.h firmware/c5/include/ap_credentials.h
```

把新文件里的 `HEXAPOD_AP_PASSWORD` 改为自己的 8 至 63 字节热点口令。此文件已由 Git 忽略。随后分别生成固件和 LittleFS 网页镜像。

```powershell
pio run -d firmware/c5
pio run -d firmware/c5 -t buildfs
```

首次部署须同时写入固件和 LittleFS 镜像。连接机器人热点后，浏览器访问网关地址即可进入控制页。

### ESP32-C6

在已启用 ESP-IDF 的终端执行以下命令。[组件清单](firmware/c6/main/idf_component.yml) 指定 LVGL 9.3.0，首次构建需要联网获取依赖。

```powershell
Set-Location firmware/c6
idf.py set-target esp32c6
idf.py build
```

## 上游项目与署名

C5 固件基于 [ViolinLee / NodeHexa](https://github.com/ViolinLee/NodeHexa)（Copyright © 2024 ViolinLee），保留了原项目对 [SmallpTsai / hexapod-v2-7697](https://github.com/SmallpTsai/hexapod-v2-7697) 和 [ViolinLee / PiHexa18](https://github.com/ViolinLee/PiHexa18) 的署名。毕设在此基础上完成双板适配、连续步态、姿态反馈和板间通信等工作。

C5 衍生固件遵循 [GNU GPL v3](firmware/c5/LICENSE)。2026 年 12 月 23 日整理公开版本时，将热点口令移至本地配置，分离了第三方依赖和设备专属设置。ArduinoJson、AsyncTCP、ESPAsyncWebServer、Adafruit 驱动及 LVGL 等依赖保留各自的许可。

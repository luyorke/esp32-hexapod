# RISC-V 六足机器人控制系统

本科毕业设计。两块 ESP32 分担运动控制和姿态估计，让六足机器人在切换步态和走斜坡时保持机身平稳。

<table>
<tr>
<td width="38%" align="center">
<a href="https://github.com/luyorke/esp32-hexapod/raw/refs/heads/main/media/hexapod.mp4"><img src="media/hexapod.gif" width="280" alt="六足机器人整机俯视及 ESP32-C6 机载屏幕特写"></a>
</td>
<td valign="middle">

### 真机演示

[整机与机载屏幕特写 · 下载 10.6 秒无声 MP4](https://github.com/luyorke/esp32-hexapod/raw/refs/heads/main/media/hexapod.mp4)

**运动控制**　ESP32-C5 每 20 ms 更新足端目标，经过逆运动学计算关节角度，由两块 PCA9685 驱动 18 路舵机。

**姿态反馈**　ESP32-C6 以 100 Hz 采集 IMU 数据。启用姿态回传后，每秒向 C5 发送 50 帧，供步态控制器修正机身姿态。

[运动控制固件](firmware/c5) · [姿态与显示固件](firmware/c6)

</td>
</tr>
</table>

## 从足端轨迹到机身姿态

1. **规划步态。** 为每条腿设置一个 Hopf 振荡器，利用相位耦合协调六条腿的支撑和摆动。连续步态和预先计算的离散轨迹表共用同一套关节控制接口。
2. **计算关节角。** 根据单腿 D-H 模型建立足端位置和关节角之间的关系。控制器对六条腿分别求解逆运动学，把目标角度转换为舵机 PWM 信号。
3. **闭环补偿。** C6 融合 QMI8658A 的加速度计和陀螺仪数据，经 UART 发送横滚角、俯仰角与偏航角速度。C5 根据姿态偏差调整各腿的足端目标，并对偏航运动施加阻尼。

在 PyBullet 中验证了足端轨迹和整机运动。毕业设计还对比了 **15° 斜坡** 上开启和关闭 IMU 闭环补偿的表现。开启后机身更平稳，前进方向偏差明显减小。首页录像展示整机外观和屏幕读数，斜坡结论来自单独的实机对照测试。

## 从哪里读起

| 关注点 | 入口 |
| --- | --- |
| 步态生成与姿态补偿 | [耦合振荡器](firmware/c5/src/cpg_movement.cpp) · [离散轨迹表](firmware/c5/src/generated/movement_table.h) |
| 从足端到舵机 | [单腿运动学](firmware/c5/src/leg.cpp) · [舵机驱动](firmware/c5/src/servo.cpp) |
| 姿态估计与显示 | [IMU 融合](firmware/c6/components/imu_ahrs) · [LVGL 屏幕](firmware/c6/components/lcd_display) |
| 双板通信 | [C5 帧解析](firmware/c5/src/serial_protocol.cpp) · [C6 通信组件](firmware/c6/components/cerebellum_protocol) |
| 浏览器操作 | [遥控、舵机校准与动作规划页面](firmware/c5/data) |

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

首次部署须同时写入固件和 LittleFS 镜像。连接机器人热点后，浏览器访问网关地址即可进入控制页，`/calibration` 用于舵机校准，`/planner` 用于动作规划。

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

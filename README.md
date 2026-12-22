# 工训智能搬运小车 · 核心版 1.5.0

四轮麦克纳姆底盘的完整比赛能力，收敛为一套直接的控制骨架：

- **STM32F407**：四路 PWM、四路编码器、50 ms 轮速 PI、麦轮运动学。
- **姿态与定位**：MPU-6050、侧装 IMU 三步标定（`~0/~1/~2`）、Flash 持久化、静止自动找回水平。
- **运动**：`G/T` 相对定距定角，`goto` 绝对定位，路径点执行、停留、预测制动与失速停车。
- **执行机构**：三路舵机（含本地 50 Hz S 曲线）、X42S 丝杆（限流、到位、失步/通信故障保护与续行）、K230 串口协议。
- **任务**：扫码任务码解析、1296 组合法性校验、24 步取放顺序预览。当前固件提供各执行能力与协议，`qr plan` 只预览，不是无人值守的整场取放总控。
- **RoutePad**：Android 蓝牙遥控、实时位姿、三步标定、六向按住行驶/松手制动、分段测线、CSV 导出。
- **ESP32-S3**：OV2640 扫码，可同时作为 STM32 的 BLE UART 桥。

本轮删掉的是旁路而不是比赛能力：旧桌面 GUI、独立摄像头预览/截图、IMU 回放、旧路线净距脚本、PC 舵机斜坡调试器、`trial` 带外监控、只供台架使用的 duty/符号命令、原厂片内兼容字段和重复状态。Flash 参数布局与已有标定保持逐字节兼容。

## 结构

```text
firmware/f407_4motor/
  src/main.c              启动、50 ms 控制时基、IMU 失效保护
  src/console.c           串口/BLE 命令适配层
  src/config.c            Flash 参数与 IMU 标定
  src/motor.c encoder.c   四路 PWM / 编码器
  src/speed_ctrl.c        轮速 PI
  src/chassis.c           麦轮正逆运动学
  src/imu.c inertial.c    采样、姿态、速度与位置估计
  src/profile.c motion.c  制动规划、在线点执行
  src/nav.c               绝对导航与路径
  src/teach.c             RoutePad 分段测线协议
  src/servo.c servo_pwm.c 三路舵机与本地平滑
  src/stepper.c           X42S 状态机
  src/k230.c competition.c task_code.c  视觉与任务码
android/RoutePad/         Android 源码，无 Gradle/第三方运行库
esp32/qr_bridge/          ESP-IDF 5.3.2 工程
tools/                    命令行 BLE、路段汇总、离线回归
```

## 离线检查与构建

在仓库根目录执行：

```bash
python -m pip install -r requirements.txt
python -B tools/test_all.py
```

测试覆盖四轮控制、预测制动、IMU、手动测线帧、舵机、X42S、K230、任务码、RoutePad 状态机和扫码解码。只运行主机测试，不连接硬件。

STM32 固件（Arm GNU Toolchain，带 newlib-nano）：

```bash
python firmware/f407_4motor/build.py
```

输出位于 `firmware/f407_4motor/build/`，应用不得越过 `0x080E0000` 的配置扇区。`FIELD_TEST_BOOT=1` 关闭 Flash 路径自动执行和云台启动脉冲。比赛路线由 PE2 按钮启动。

原料区抓取训练镜像只等待屏幕内出现物料，不跑路线、二维码或丝杆找高：

```bash
python firmware/f407_4motor/build.py --raw-pick
```

按 PE2 后云台转到 180°并打开补光，丝杆保持操作人员预先调整并记忆的当前高度，K230 随即持续找物料。首次识别前不会因为 60 秒超时退出；锁定目标并完成圆心对准后，丝杆下降 50 mm，K230 再用 `TRA1` 检查红色。红色结果稳定后，夹爪从 110°合到 12.5°，随后保持舵机姿态并停在 `DONE`。输出位于 `firmware/f407_4motor/build/raw_pick/`。

Android（JDK 17、Android SDK 35 / build-tools 35.0.0，设置 `ANDROID_HOME`）：

```bash
python android/RoutePad/test.py
python android/RoutePad/build.py
```

产物为 `android/RoutePad/build/RoutePad-1.5.0.apk`，调试签名。

ESP32-S3（已激活 ESP-IDF 5.3.2 终端）：

```bash
cd esp32/qr_bridge
idf.py -DQR_BLE_DEBUG=ON build    # 扫码 + BLE 串口桥（RoutePad 使用此档）
idf.py -DQR_BLE_DEBUG=OFF build   # 只扫码，USB 串口调试可用
```

`QR_BLE_DEBUG=ON` 时，蓝牙发送 `cam?` 可查询相机状态和帧数，`cam!` 可获取一帧 160×120 灰度图。通过 UART0 的 USB 转串口可用 1500000 波特率发送字节 `0x01` 开启预览、`0x02` 关闭预览。调试预览和截图请在停车时使用，避免打断扫码。

旧版整场工程停车时通过 STM32 控制台发送 `qr scan` 可单独扫码，发送 `qr` 查看结果。ESP32 优先解码原图，失败后尝试两种窗口大小的局部二值化。连续两帧读到相同合法任务码后，ESP32 通过 UART1 回传带请求编号和 CRC 的结果。STM32 每 2 秒重发同一个扫码请求，单轮最多等待 10 秒，ESP32 重启后仍能继续本次扫码。ESP32 相机初始化失败时会自动释放驱动并循环重试，每次上电记录复位原因。

## 第一阶段固件 stage1-qr

默认编译入口为 `firmware/f407_4motor/stage1/main.c`。主控使用已保存的 IMU 和丝杆高度标定。上电立即制动，满 1 秒后依次命令云台 17°、夹爪 110°、载物台 0°。每步预留 800 ms，三路释放后进入待命，丝杆保持现有位置不动。PC13 常亮表示上电舵机初始化完成，但按键不再预先检查底盘稳定、IMU 或相机高度。按下 PE2 后云台先转到 180°，等待 800 ms 后丝杆才开始移动到已保存的相机高度；再等待 800 ms 恢复载物台，再等待 800 ms 恢复夹爪。灯环从按下 PE2 起亮到 K230 区号识别结束。舵机采用开环定时，丝杆用驱动器反馈确认。

松开按键至少 1 秒且底盘稳定后，主控请求本轮区号。1 号依次左移 150 mm、后退 1040 mm、左移 100 mm，逐段检查停稳记录及航向。2 号原地停车并报告 `ZONE2_STOP,zone=2`，PC13 每 2 秒闪两次。区号无效或超时则停车报错。

扫码期间原地制动，STM32 每 2 秒重发同一请求。每轮最多等待 10 秒，超时用 PB8 拉低 ESP32 的 EN 120 ms，释放后等 1.2 秒再以新编号重试，直到成功或中止。合法回包进入 `QR_READY`，PC13 每 2 秒闪三次，两批任务保存在 RAM 至复位。阶段结束后重新试车需放回起点并复位。

PE2 接常开按钮至 GND，PE3 接独立供电、共地的 16 颗 WS2812 灯环 DIN。串口 `mission` 或 `t` 查询阶段，`qr` 查询任务。运行中再按 PE2 或发送 `S` 中止。故障时 PC13 快闪。旧路线和手动运动指令仅在完整工程提供。

## 临时跳过二维码的完整赛项构建

```bash
python firmware/f407_4motor/build.py --skip-qr
```

该命令编译完整赛项状态机，并跳过二维码靠近、等待和回退动作。第一条路线结束后直接接到扫码后的第 2 段路线。临时任务码固定为 `123+132+231+321`，仍会进入粗加工区、暂存区、第二批搬运和返回流程。输出位于 `firmware/f407_4motor/build/full/`。

该完整工程的当前上电姿态只设置夹爪 110°，等待 500 ms 后再设置载物台 0°，两路舵机持续保持 PWM。云台暂不下发角度，丝杆保持现有位置。按下 PE2 时云台转到 180°并立即打开灯环，等待 500 ms 后由 K230 直接识别启停区；启动流程不再移动丝杆，后续任务中的丝杆动作保持不变。

使用 `python firmware/f407_4motor/build.py --full` 可重新编译保留二维码扫描的完整工程。默认不带参数时仍编译第一阶段 `stage1-qr`。

## 旧版整场工程的调试命令

运行 `python firmware/f407_4motor/build.py --full` 可单独编译旧版，输出到 `build/full/`。下表适用于该版本。

| 命令 | 作用 |
|---|---|
| `S` | 底盘、丝杆、路径、测线、扫码和 K230 停止 |
| `pose` / `zero` / `imu` / `imuinit` / `t` | 状态、原点、IMU 恢复、轮速状态 |
| `~0` `~1` `~2` | 依次水平、垫高车头 10°～15°、放平；成功后写 Flash |
| `~A` / `~E` | RoutePad 合同开始/结束测线；`~X` 停止 |
| `G f|b|l|r mm` / `T deg` | 相对定距/定角 |
| `goto x y [deg]` | 绝对坐标与可选航向 |
| `pt x y [deg] [dwell]` / `plist` / `pclear` / `prun` / `pstop` | 路径点、列表、清空、执行、停止 |
| `dwell [ms]` / `auto 0|1` / `loop 0|1` / `save` / `restore` | 默认停留、配置与 RAM 恢复 |
| `cal [kx ky kw]` / `prof [...]` / `k kp ki` | 前馈换算、速度和轮速环参数 |
| `J ...` | 舵机角度/脉宽/回中/释放/平滑/限幅/启动角 |
| `step ...` | X42S 状态/限流/移动/停止/复位 |
| `qr scan|plan` / `k230 ...` | 请求扫码、预览任务；K230 指令与状态 |

电脑命令行可用 `CAR_BLE_ADDRESS=<设备地址>` 指定本车，再执行 `python tools/ble_cli.py pose`。RoutePad 只导出 `<时间>-legs.csv`；用 `python tools/route_report.py <文件...>` 汇总多次测线。旧版的实时高频日志、原始 IMU 数值窗、轨迹图和独立摄像头预览不在核心版内。

## 接线与存储

- 控制台/ESP32 桥：USART1 `PA9=TX, PA10=RX, 115200`。
- K230：USART3 `PD8=TX, PD9=RX, 115200`。
- X42S：UART4 `PC10=TX, PC11=RX, 115200`，模块自动收发，无 DE 控制。
- IMU：软件 I²C `PB10=SCL, PB11=SDA`。舵机默认直连 `PE5/PB9/PB14`；上电会扫描 PCA9685 的 I²C1 `PB8/PB9` 和 I²C3 `PA8=SCL/PC9=SDA`。当前整车使用 `PA8/PC9`，PCA 输出映射为 `CH0=载物台、CH1=云台、CH2=夹爪`。
- 参数在 Flash 扇区 11 `0x080E0000`。`config.h` 的旧前缀、舵机块和尾部 48 字节 IMU 标定块布局不变，已有的标定、舵机限幅、路径与参数可继续读取。

实车首次使用或安装变化后按 `~0 → ~1 → ~2` 标定。`G/T/goto/prun` 需要姿态有效且车已停稳；RoutePad 手动测线的 400 ms 失联保护和松手制动始终生效。断电、载物、升降动作和带载测试按现场规程执行。

原创代码许可见 [LICENSE](LICENSE)，第三方组件见 [THIRD_PARTY.md](THIRD_PARTY.md)。

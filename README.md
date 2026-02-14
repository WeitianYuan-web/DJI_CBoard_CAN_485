# STM32 四轮全向移动平台控制系统

基于STM32F407IGH6的完整电机控制解决方案，支持C620电调、全向轮运动学、PID控制和实时调试。

## ✨ 主要特性

### 🎯 核心功能
- ✅ **四轮全向轮运动学** - 完整的正逆解算法
- ✅ **PID速度闭环** - 每个电机独立PID控制
- ✅ **速度平滑控制** - 带加速度限制的平滑启停
- ✅ **里程计计算** - 实时位置和姿态估计
- ✅ **双CAN总线通信** - 独立控制底盘(CAN1)和供弹(CAN2)
- ✅ **UART/RS485控制** - 115200bps双向通信，支持状态反馈
- ✅ **RTT实时调试** - 无需占用UART的调试输出

### 🛡️ 安全机制
- ⏱️ 控制超时保护（500ms自动停止）
- 🚦 速度和加速度限制
- 🔄 DMA高效数据传输
- ⚠️ 错误检测和恢复

## 📁 项目结构

```
DJI_CBoard_CAN_485/
├── Core/
│   ├── Inc/
│   │   └── main.h                    # 参数配置、宏定义
│   └── Src/
│       └── main.c                    # 主程序、控制逻辑
├── SeggerRTT/                        # RTT调试功能
│   ├── SEGGER_RTT.*                  # RTT核心文件
│   ├── rtt_printf.*                  # 支持浮点数的打印
│   └── RTT完整使用指南.md
├── test_control.py                   # Python测试脚本
├── README_MOTOR_CONTROL.md          # 电机控制详细说明
├── RTT调试指南_电机控制.md         # RTT调试说明
└── CMakeLists.txt                   # 构建配置
```

## 🚀 快速开始

### 1. 硬件准备

**所需硬件：**
- STM32F407IGH6 开发板
- 4个C620电调 + M3508电机
- RS485模块
- 调试器（J-Link/ST-Link/MicroLink）

**硬件连接：**
```
STM32F407          连接设备
-----------       ------------
PD1 (CAN1_TX) ->  CAN_H (底盘电机)
PD0 (CAN1_RX) ->  CAN_L (底盘电机)
PB6 (CAN2_TX) ->  CAN_H (供弹电机)
PB5 (CAN2_RX) ->  CAN_L (供弹电机)
PA9 (TX1)     ->  RS485 TX
PB7 (RX1)     ->  RS485 RX
PB13          ->  RS485 DE
```

### 2. 编译和烧录

```bash
# 编译项目
cmake --build cmake-build-debug --target DJI_CBoard_CAN_485.elf

# 烧录固件 (使用你的烧录工具)
# 固件位置: cmake-build-debug/DJI_CBoard_CAN_485.hex
```

### 3. 启动RTT调试

#### 使用MicroLink
```python
RTTView.start(0x20000000, 131072, 0)
```

#### 使用J-Link RTT Viewer
1. 选择设备: STM32F407IG
2. 连接并启动RTT

### 4. 发送控制指令

```bash
# 安装Python依赖
pip install pyserial

# 自动测试模式（测试各种运动）
python test_control.py COM3 -t

# 交互式控制模式
python test_control.py COM3 -i
> 0.5 0 0 0      # 前进0.5m/s
> 0 0.5 0 0      # 左移0.5m/s
> 0 0 1.0 0      # 逆时针旋转
> 0 0 0 -3200    # 原地供弹 (-3200 RPM)-每秒8发
> 0 0 0 1200
> 0.2 0 0 120    # 前进并发射
> s              # 停止
```

## 📊 实时调试输出

启动RTT后，你会看到：

```
=================================
四轮全向移动平台控制系统
MCU: STM32F407IGH6
系统时钟: 168 MHz
电机数量: 4
=================================

系统初始化完成，等待控制指令...

========== 系统状态 (T=1000 ms) ==========
【电机状态】
  电机1: 速度=120 RPM (0.21 m/s), 角度=3456, 转矩=245, 温度=35°C
  ...
【速度控制】
  目标速度: vx=0.50, vy=0.00, vw=0.00 m/s
  当前速度: vx=0.48, vy=0.02, vw=0.01 m/s
【里程计】
  位置: x=1.234 m, y=0.567 m
  姿态: θ=0.123 rad (7.0°)
【通信状态】
  ✓ 正常 (上次接收: 45 ms前)
=========================================
```

## ⚙️ 参数配置

### 机器人参数 (Core/Inc/main.h)

```c
#define ROBOT_RADIUS      0.3f      // 机器人中心到轮子距离(m)
#define WHEEL_RADIUS      0.0635f   // 轮子半径(m)
#define GEAR_RATIO        36.0f     // 电机减速比

#define MAX_LINEAR_VELOCITY      4.0f   // 最大线速度(m/s)
#define MAX_ANGULAR_VELOCITY     3.14f  // 最大角速度(rad/s)
#define MAX_LINEAR_ACCELERATION  6.0f   // 最大线加速度(m/s²)
#define MAX_ANGULAR_ACCELERATION 6.0f   // 最大角加速度(rad/s²)
```

### PID参数 (Core/Src/main.c)

```c
// 在main函数中修改
PID_Init(&motors[i].pid, 0.5f, 0.1f, 0.0f, 10000.0f);
//                       ↑Kp   ↑Ki   ↑Kd   ↑限幅
```

## 🎮 控制帧格式

通过UART1(RS485)发送控制帧：

| 偏移 | 长度 | 类型  | 说明 |
|------|------|-------|------|
| 0    | 1    | uint8 | 帧头 (0xAA) |
| 1    | 4    | float | vx (m/s) |
| 5    | 4    | float | vy (m/s) |
| 9    | 4    | float | vw (rad/s) |
| 13   | 4    | float | feed_rpm (RPM) |

**总计**: 17 字节

通过UART1(RS485)接收反馈帧：

| 偏移 | 长度 | 类型  | 说明 |
|------|------|-------|------|
| 0    | 1    | uint8 | 帧头 (0x55) |
| 1    | 4    | float | x (m) |
| 5    | 4    | float | y (m) |
| 9    | 4    | float | theta (rad) |
| 13   | 4    | float | real_vx (m/s) |
| 17   | 4    | float | real_vy (m/s) |
| 21   | 4    | float | real_vw (rad/s) |
| 25   | 4    | float | real_feed_rpm (RPM) |
| 29   | 1    | uint8 | 帧尾 (0xAA) |

**总计**: 30 字节

## 📚 文档说明

- **README_MOTOR_CONTROL.md** - 电机控制完整说明
  - 运动学原理
  - PID调优指南
  - 控制示例
  - 故障排查

- **RTT调试指南_电机控制.md** - RTT调试说明
  - 如何使用RTT
  - 输出信息解读
  - 性能优化
  - 调试技巧

- **SeggerRTT/RTT完整使用指南.md** - RTT通用指南
  - RTT基础知识
  - 函数API
  - 常见问题

## 🔧 常见问题

### Q: 电机不转？
1. 检查CAN总线连接和终端电阻
2. 确认电机ID设置为1-4
3. 使用RTT查看是否收到CAN反馈

### Q: 运动方向错误？
1. 检查轮子安装方向
2. 调整运动学公式中的符号
3. 确认电机相序正确

### Q: 看不到RTT输出？
1. 确认使用正确的RAM地址: `0x20000000`
2. 确认RAM大小: `131072` (128KB)
3. 尝试复位后重新连接

### Q: 控制超时频繁？
1. 检查RS485连接
2. 确认波特率为115200
3. 检查控制帧格式是否正确

## 📈 性能数据

```
编译结果:
  FLASH: 44860 字节 (4.28%)
  RAM:   6008 字节 (4.58%)

控制周期:
  速度控制: 20ms (50Hz)
  状态打印: 1000ms (1Hz)
  
通信速率:
  CAN: 1 Mbps
  UART: 115200 bps
```

## 🔄 版本历史

### v1.2.0 (当前版本)
- ✅ 新增RS485反馈帧，实时返回机器人状态
- ✅ 更新Python测试脚本，支持双向通信测试
- ✅ 优化控制-反馈时序

### v1.1.0
- ✅ 新增供弹电机控制 (CAN2)
- ✅ 升级控制协议支持供弹转速
- ✅ 更新Python测试脚本支持新协议
- ✅ 修复USART1 RX引脚文档错误 (PB7)

### v1.0.0
- ✅ 完整的电机控制功能
- ✅ 四轮全向轮运动学
- ✅ PID速度闭环控制
- ✅ 速度平滑控制
- ✅ 里程计计算
- ✅ UART/RS485控制接口
- ✅ RTT实时调试
- ✅ Python测试脚本

## 📝 许可证

本项目基于ESP32版本移植，保留原有许可证。

## 🙏 致谢

- SEGGER RTT - 优秀的实时调试工具
- STM32 HAL库 - 完整的硬件抽象层
- DJI RoboMaster - C620电调参考

---

**开发平台**: CLion + arm-none-eabi-gcc  
**目标芯片**: STM32F407IGH6  
**更新日期**: 2026-01-11

**Happy Coding!** 🎉

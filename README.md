# 秦皇汉武 · 悍武帝（萝卜杯电控代码）

萝卜杯参赛机器人嵌入式代码仓库，包含车端主控与遥控器端两个独立 STM32 工程，通过 LoRa 模块实现无线通信。当前上场分支为 `main`。

## 团队分工

| 成员 | 负责方向 | 核心模块 |
| --- | --- | --- |
| **公宇昊** | 底盘底层与整个自动阶段（除遥控外全部底盘内容） | 电机驱动、麦克纳姆轮运动学解算、编码器驱动与测速、PID 控制算法、循迹调试、视觉通信与联调 |
| **张泳威** | 机械臂与遥控系统 | 总线舵机驱动与调试、遥控器端固件、LoRa 无线通信模块、手动底盘遥控控制 |

## 工程目录

| 目录 | 主控芯片 | 作用 |
| --- | --- | --- |
| `competition_all/` | STM32F103RCT6 | 车端主控（上场版本）：自动循迹与视觉联调、手动底盘遥控、总线舵机机械臂控制 |
| `yaokong/` | STM32F103C8T6 | 遥控器端：摇杆与按键采集消抖、LoRa 遥控指令发送 |

```text
qinhuanghanwu/
├── competition_all/
│   ├── competition.ioc          # CubeMX 工程配置
│   ├── Core/Inc, Core/Src       # 车端应用代码：motor / encoder / chassic / pid / line / vision / auto_task / rc / chassis_rc / remote.pid / servo / arm
│   ├── Drivers/                 # HAL 库 + CMSIS
│   ├── cmake/                   # CubeMX 生成的 CMake 工具链与源文件列表
│   ├── CMakeLists.txt
│   ├── CMakePresets.json
│   └── STM32F103XX_FLASH.ld
└── yaokong/
    ├── yaokong.ioc              # CubeMX 工程配置
    ├── Core/Inc, Core/Src       # 遥控器代码：main / adc / dma / gpio / usart / lora / remote
    ├── Drivers/                 # HAL 库 + CMSIS
    ├── cmake/
    ├── CMakeLists.txt
    ├── CMakePresets.json
    └── STM32F103XX_FLASH.ld
```

## 编译环境与构建

- 工具链：`arm-none-eabi-gcc` + `CMake`（≥ 3.22）+ `Ninja`（推荐用 CLion 直接打开对应子工程目录）
- 命令行构建：

```bash
# 车端主控
cd competition_all && cmake --preset Debug && cmake --build --preset Debug

# 遥控器端
cd yaokong && cmake --preset Debug && cmake --build --preset Debug
```

## 上场配置速查

- 自动阶段场地方向与模式配置位于 `competition_all/Core/Src/auto_task.c`：`AUTO_SIDE`（`1` 蓝方 / `-1` 红方）、`AUTO_DEBUG`（`0` 正式比赛 / `1` 调试模式）。
- 车端上电默认进入手动模式，按遥控器 `CTRL` 键可在自动与手动模式间切换。

# 秦皇汉武 —— 悍武帝（舵机云台 + LoRa 遥控）

萝卜杯参赛项目的嵌入式代码，由两个独立的 STM32 工程组成，两者通过 LoRa 模块无线通信。

| 目录 | 主控 | 作用 |
| --- | --- | --- |
| `duoji1.1yuntai/` | STM32F103RCT6 | 云台：ZLink 总线舵机控制、机械臂动作、接收遥控指令 |
| `yaokong/` | STM32F103C8T6 | 遥控器：摇杆/按键采集、LoRa 发送指令 |

## 目录说明

```
qinhuanghanwu/
├── duoji1.1yuntai/
│   ├── duoji1.1yuntai.ioc      # CubeMX 工程文件（改外设配置就改它）
│   ├── Core/Inc, Core/Src      # 应用代码：main / servo / arm / rc
│   ├── Core/Startup/           # 启动汇编文件
│   ├── Drivers/                # HAL 库 + CMSIS（勿手改）
│   ├── CMakeLists.txt          # 构建脚本
│   └── STM32F103RCTX_FLASH.ld  # 链接脚本
└── yaokong/
    ├── yaokong.ioc
    ├── Core/Inc, Core/Src      # main / adc / dma / gpio / usart / lora / remote
    ├── cmake/                  # CubeMX 生成的 CMake 工具链与源文件列表（必需）
    ├── CMakeLists.txt
    ├── CMakePresets.json
    ├── startup_stm32f103xb.s
    └── STM32F103XX_FLASH.ld
```

## 开发环境

- **STM32CubeMX**（6.x）—— 只用来改引脚/时钟/外设配置，改完重新生成代码
- **arm-none-eabi-gcc** 交叉编译器
- **CMake** ≥ 3.22
- IDE：CLion（推荐）或 VS Code + CMake Tools

## 编译

用 CLion 直接「打开」对应工程目录即可（会自动读取 CMake 配置）。

命令行方式：

```bash
# 云台
cd duoji1.1yuntai && cmake -B build -DCMAKE_BUILD_TYPE=Debug && cmake --build build

# 遥控器（工程自带 CMakePresets）
cd yaokong && cmake --preset Debug && cmake --build --preset Debug
```

产物：`build/` 下的 `.elf` / `.hex` / `.bin`。

## 代码约定

1. **业务逻辑写在独立文件里**（`servo.c`、`lora.c`、`remote.c` …），不要全塞进 `main.c`。
2. 必须改 `main.c` 时，只写在 `/* USER CODE BEGIN */` 与 `/* USER CODE END */` 之间，否则 CubeMX 重新生成会被覆盖。
3. 改完 `.ioc` 生成代码后，先本地编译一次再提交。

## 协作流程

```bash
git pull --rebase            # 开工前先同步
git checkout -b feat/xxx     # 开分支干活
git add .
git commit -m "feat: 说明改了什么"
git push -u origin feat/xxx  # 推分支
```

然后在 GitHub 上发起 Pull Request，由组内同学 review 后合并到 `main`。
**不要直接往 `main` 推送。**

## 注意

- `build/`、`cmake-build-debug/`、`.idea/` 等已加入 `.gitignore`，不要提交。
- `.ioc` 文件是工程的"源码"，必须提交；`Core/`、`Drivers/`、`cmake/` 也不能漏。
- 不要提交任何密码、密钥或本地绝对路径相关的配置。

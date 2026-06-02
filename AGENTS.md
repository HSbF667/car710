# AGENTS.md

## 用户规则
- 始终使用中文回复用户
- 称呼用户为 **Hecate**
- 每次完成代码修改后，自动审查并提交到仓库
- **编译/烧录/监视由 Hecate 本人执行**，AI 不运行 `idf.py build/flash/monitor`，只改代码并说明验证方法

## 项目概述
ESP32 5路光电管循迹小车，使用 ESP-IDF C 嵌入式开发。

## 环境配置

| 配置项 | 值 |
|--------|-----|
| ESP-IDF 版本 | v5.5.4 |
| ESP-IDF 路径 | `D:\espIDF\v5.5.4\esp-idf` |
| 目标芯片 | **ESP32** (原始版本，非 S3/C3) |
| 串口 | COM6 |
| 烧录方式 | UART (串口) |
| 工具链 | esp-clang 16.0.1 (`D:\Espressif\tools\esp-clang\...`) |

## 构建命令

```bash
# 在 wayTrack/ 目录下执行所有 idf.py 命令
# 目标芯片已由 idf.customExtraVars.IDF_TARGET 预设为 esp32

# 编译
idf.py build

# 烧录 + 监视
idf.py flash monitor
```

## 项目结构约定
- **工程目录**: `wayTrack/`，标准 ESP-IDF 项目结构
- 主程序入口: `wayTrack/main/main.c` → `app_main()`
- Flash 配置: 2MB, DIO 模式, 40MHz
- 分区方案: 单应用 `partitions_singleapp.csv` (无 OTA)
- 监视波特率: 115200
- 已编译过一次，clangd 通过 `wayTrack/build/compile_commands.json` 提供智能提示

## 硬件接口

### 光电管（5路模拟输入）
| 通道 | GPIO |
|------|------|
| 1 | 27 |
| 2 | 33 |
| 3 | 32 |
| 4 | 35 |
| 5 | 34 |

> 光电管输出模拟信号，使用 ADC 读取。
> ⚠️ GPIO 34、35 仅支持输入，无内部上拉/下拉。

### 电机控制（双路 PWM）
| 电机 | IN1 | IN2 | 编码器A | 编码器B |
|------|-----|-----|---------|---------|
| 电机A (右) | 15 | 13 | 16 | 17 |
| 电机B (左) | 25 | 14 | 18 | 19 |

> 使用双路 PWM 控制（IN1/IN2 分别控制正反转及调速）。

### 其他
| 外设 | GPIO |
|------|------|
| LED | 22 |

## 注意事项
- settings.json 中的 openocd 配置已设为 `board/esp32-wrover.cfg`，若使用不同调试器请调整
- 已移除 MicroPython 相关配置，本工程仅使用 C/ESP-IDF
- `wayTrack/sdkconfig` 由 `idf.py` 自动生成，仅通过 `idf.py menuconfig` 修改
- **Debug 串口输出**走 `fwrite(stdout)` VFS 路径（`/dev/console` → `/dev/uart/0`），与 `printf` 同通道，禁止使用 `uart_write_bytes`

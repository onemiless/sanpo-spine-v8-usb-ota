# SANPO SPINE V8 V83 客户二次开发工程

## 快速开始

1. 在 STM32CubeIDE 中选择 `File > Import > Existing Projects into Workspace`；
2. 导入本目录，工程名为 `sanpo_v8_g0b_hse_framework`；
3. 选择 `Release` 并构建；
4. 客户业务从 `CustomerApp/Src/customer_protocol.c` 开始修改。

## 已保留的原厂功能

- USB 管理口协议模式；
- USB `gs_usb` / SocketCAN 透传；
- 两路独立 USB RS485 串口透传；
- SPI 转 FDCAN/CAN/RS485；
- 两路 FDCAN/CAN 和两路 RS485 路由；
- 离线批量指令；
- V83 通信参数持久化与运行时恢复。

这些功能位于 `Libs/libloop_function_v8_g0.a`，客户不需要也不应重新实现。

## 客户可用资源

| 资源 | 引脚/配置 | 客户任务入口 |
| --- | --- | --- |
| USART3 | PB10 TX、PB11 RX，115200-8-N-1 | `CustomerProtocol_UART3Frame()` |
| I2C1 | PA9 SCL、PA10 SDA，100 kHz | `CustomerProtocol_I2CProcess()` |
| ADC1 | PB0/IN8、PB1/IN9 | `CustomerProtocol_ADCProcess()` |
| 后台任务 | 每 10 ms 调用 | `CustomerProtocol_BackgroundProcess()` |

USART3 示例使用任务上下文轮询接收，不占用或改变 V83 核心 HAL 回调链。单次客户处理应保持短小、非阻塞；持续高流量业务应增加客户自己的队列或 DMA 状态机并重新进行并发压力测试。

## 禁止修改的资源

- FDCAN1/FDCAN2、USART1/USART2、SPI2 和 USB 复合设备；
- 原厂 FreeRTOS 通信任务的优先级、栈大小和任务入口；
- `STM32G0B1RCTX_FLASH.ld` 中的固件区、参数区与安全信息区；
- `Libs/libloop_function_v8_g0.a` 的 ABI 和编译架构。

这是冻结的 STM32CubeIDE/GCC 发布工程，故意不包含 `.ioc`。如需完全重新规划硬件与协议，请使用 `direct-development` 下的直接开发工程。

## V83 同步记录（2026-10-29）

本工程的通信静态库、USB 复合层和预编译固件已同步到现有 V83 源码。V83 的错误帧、Warning/Passive/Bus-Off、恢复完成状态及 bit 18/request 32 恢复接口均保留。

使用 `Tools/build.ps1 -RootPath <工程目录> -Configuration Release` 可独立构建；每颗 MCU 仍提供两路 CAN 和两路 RS485。USART3 默认按换行符分帧，裸 PING 不会立即回复。新构建的客户框架尚需板上回归，详见工程内 VALIDATION_REPORT_CN.md。

## USB OTA 实机升级（Mac，2026-11-26）

两颗 MCU 分别升级。已验证的固件在 `Build/USB_OTA/spine_v8_v83_usb_ota.bin`，SHA-256 为 `fb63f96a188dcda76a4a35a1647cb3757bc16bf7fffa198c678653ea2a1fce6a`。发布包内其他原始报告描述的是此前的版本。

管理口识别 `AT+OTA\r\n` 并返回 `OTA\r\n`。后台等待回复发出，再用复位标记进入系统 ROM。复位入口短暂拉低 D+，让板载 Hub 识别设备切换。

以下操作从本项目目录执行，使用 dfu-util 0.11。把 SN 设为目标序列号。每颗单独使用一个新目录保存完整刷前备份。以下长度和分页命令仅适用于本次已验证的 BIN。

```sh
set -e
SN=206C387F4B4B  # 另一颗为 2077308F4D4D
BIN=Build/USB_OTA/spine_v8_v83_usb_ota.bin
DIR=$(mktemp -d "$PWD/usb-backup-$SN-XXXXXX")
test "$(shasum -a 256 "$BIN" | cut -d' ' -f1)" = fb63f96a188dcda76a4a35a1647cb3757bc16bf7fffa198c678653ea2a1fce6a
python3 Tools/usb_ota.py "/dev/cu.usbmodem${SN}2"
sleep 2
dfu-util -d 0483:df11 -S "$SN" -a 0 -s 0x08000000:262144 -U "$DIR/before.bin"
test "$(wc -c < "$DIR/before.bin" | tr -d ' ')" = 262144
cp "$DIR/before.bin" "$DIR/expected.bin"
dd if="$BIN" of="$DIR/expected.bin" bs=79740 conv=notrunc
dd if="$DIR/expected.bin" of="$DIR/pages.bin" bs=2048 count=39
dfu-util -d 0483:df11 -S "$SN" -a 0 -s 0x08000000 -D "$DIR/pages.bin"
dfu-util -d 0483:df11 -S "$SN" -a 0 -s 0x08000000:262144 -U "$DIR/after.bin"
cmp "$DIR/expected.bin" "$DIR/after.bin"
python3 Tools/usb_ota_finish.py "$SN"
```

校验通过后，最后一条命令让目标退出 DFU，并等待同一序列号的管理口恢复。看到 `restarted` 和 `V83` 即表示升级结束。两颗均已实测全程 USB 供电自动重启。禁止全片擦除。CAN、RS485 和 SPI 业务未做本次实机回归。

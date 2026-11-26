# SANPO SPINE 完整版 V83 二次开发框架验证

本文保留下方原 SDK 的历史验证记录；新增 USB OTA 补丁的构建、命令测试及刷写状态见 `README_CN.md` 和 `Validation/usb_ota_artifact_checks.json`。

日期：2026-10-29。旧框架、通信库及客户 BIN 原为 V82，本次已同步到现有 V83 生产源码。目标板为完整版，整板 4 路 CAN/CAN FD + 4 路 RS485；单颗 MCU 管理两路 CAN 和两路 RS485。

## 结果

| 配置 | text | data | bss | 结果 |
| --- | ---: | ---: | ---: | --- |
| development-Release | 79148 | 0 | 119468 | PASS |
| development-Debug | 79148 | 0 | 119468 | PASS |
| customer-Release | 79148 | 0 | 119468 | PASS |
| customer-Debug | 79148 | 0 | 119468 | PASS |

工具链为 STM32CubeIDE 2.2.0 / GNU Tools for STM32 14.3.rel1。原链接脚本的 RWX LOAD segment 警告保留，未出现编译器警告或构建错误。程序区限制 112 KiB，RAM 144 KiB。

内部 SDK 开发工程及独立客户框架的 Debug/Release 运行 BIN 四份逐字节一致。匹配通信静态库的两个发布副本哈希一致；CustomerApp 的 4 个源码文件保持原字节内容。

通信核心 C/H 和 USB 复合层与现有 V83 生产源码一致；核心任务创建、优先级、栈配置和 CAN/RS485/USB/SPI 通信任务保持不变。客户工程的构建路径已改为本工程路径，Libs 继续自包含。

四个 ELF 检查均通过：AT+VER 返回 V83，230 字节 USB 配置描述符、7 个 interface、3 个 CDC、每 MCU 两个 gs_usb CAN 通道、72 字节扩展位时序、60 MHz CAN 时钟、bit 12 错误上报及 bit 18 恢复特性、错误/恢复函数和客户资源句柄均正确；Flash/RAM 均未越界。

CustomerApp 和 CustomerProtocol 已使用实际 C 源码编译为 Cortex-M0+ 指令并离线执行，UART I/O 使用替身。验证了 PING/PONG、LF/CRLF、分包、裸 PING 等待换行、二进制不匹配、接收溢出和非法发送参数。原先文档声称裸 PING 可立即回复，与实际按换行分帧的实现不符，现已更正文档。

生产 V83 工程及上一轮 Lite 交付的 1010 个受保护文件校验未变化。没有向硬件发送数据或烧录；更新后客户框架的实物收发、并发、断电保持和 Bus-Off 故障注入仍需板上回归。

## 当前产物

- `Firmware/spine_v8_v83_customer_framework.bin`：主程序，BIN 写入地址 0x08000000。
- 同名 HEX/ELF：已带地址或符号信息。
- `Libs/libloop_function_v8_g0.a`：客户工程使用的 V83 静态库。
- `VERSION.txt` 和 `SHA256SUMS.txt`：版本及校验和。

旧 V82 文件已从当前 Firmware/Libs 位置替换，历史备份仅保留在内部开发目录 Validation/backups/pre_v83，不进入新客户 SDK 包。保留设备身份、参数和批量任务区，不执行全片擦除。

运行 BIN SHA256：`723494d450bdc64e22467f320497855cf64ab558ff644fe2ece20f5798578b4f`。
静态库 SHA256：`2c5fcbb37f08a206ed7ee7caaf89b8f9c5140fcd68eab9ad65b03a41b5d44d9f`。

原始构建及离线测试证据见 Validation。此记录不能代替板上验证。

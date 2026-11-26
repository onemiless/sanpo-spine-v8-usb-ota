# SANPO SPINE V8 双 STM32G0B1 网关（Phase 0 / Phase 1）

`SANPO_USB_OTA/` 是已验证的 V83 恢复基线，本目录不修改其中任何文件，只在构建时只读引用其 ST HAL、CMSIS 和 USB Device Library 源码。网关固件为裸机超级循环 + HAL 中断 + DMA，不链接 `libloop_function_v8_g0.a`，不使用 FreeRTOS。

## 架构

| 端口 | MCU | 外设 | Phase 1 行为 |
| --- | --- | --- | --- |
| CAN1（C3 bus1） | MCU1 | FDCAN1 PB8/PB9 | Normal 模式接收，无应用层发送 |
| CAN2（车侧） | MCU1 | FDCAN2 PB5/PB6 | 硬件 `FDCAN_MODE_BUS_MONITORING`，0-TX |
| CAN3（车侧） | MCU2 | FDCAN1 PB8/PB9 | 硬件 Bus Monitoring，0-TX |
| CAN4（车侧） | MCU2 | FDCAN2 PB5/PB6 | 硬件 Bus Monitoring，0-TX |

- 时钟：HSE 8 MHz → PLL 60 MHz（SYSCLK 与 FDCAN 内核时钟），USB 由 HSI48 + CRS 提供；500 kbit/s Classic CAN，采样点 80%。
- 0-TX 双重保证：车侧控制器为硬件监听模式；`GwTxGate_Allowed()` 在 Phase 1 与 `SAFE_*` 模式下恒为拒绝；`verify_gw_elf.py` 确认镜像中未链接任何 FDCAN 发送函数，状态中的 `tx_frames` 恒为 0。
- SPI1（PA4–PA7，DMA1 Ch1 RX / Ch2 TX）：MCU1 主机（软件片选），MCU2 从机（硬件 NSS）。每次固定 256 字节全双工，最多 12 帧，CRC-16，Go-Back-N 重传（窗口 4），CRC 错误或 MCU1 环形缓冲背压时重传而不丢帧。积压时轮询间隔从 1 ms 缩短到 500 µs（理论峰值 24,000 fps），MCU2 在 CS 拉高后于主循环中完成解包、组帧与重装 DMA。
- 配置（Config v3，984 字节）：最多 96 条规则、48 条指纹、`expected_port_map[3]`、CRC-32。静态校验拒绝正向同 ID 冲突、反向多出口、同 ID 正反向回环、非法总线/DLC；反向规则必须指定 1..8 的精确 DLC。`config_hash` 为镜像 CRC-32，内容确定则哈希确定。MCU1 写入 Flash A/B 槽，MCU2 只通过 SPI `CFG_SYNC` 保存 RAM 镜像，并以 `CFG_ACK(config_hash)` 回复。
- 线路识别：配置的逻辑总线 `LOGICAL_BUS_1..3` 通过排他指纹 `(logical_bus, can_id, exact_dlc)` 映射到 `CAN2..CAN4`。扩展帧、远程帧、DLC 为 0 或大于 8 的帧不参与识别。只有严格双射时才输出 `IDENTIFIED`；跨总线命中或两个端口命中同一逻辑总线时输出 `AMBIGUOUS`，有端口无命中时输出 `INCOMPLETE`，与期望映射不符时输出 `MISMATCH`。判定条件为 `(uint32_t)(now - start) >= 2000 ms`，32 位回绕安全。默认指纹表为空，状态为 `UNCONFIGURED`。

## Flash 分区

| 地址 | 大小 | 用途 |
| --- | --- | --- |
| `0x08000000..0x08019FFF` | 104 KiB | 应用，链接脚本硬上限 `0x0801A000` |
| `0x0801A000..0x0801AFFF` | 4 KiB | 故障/Bus-Off 快照槽 A/B，已预留并受边界检查 |
| `0x0801B000` / `0x0801B800` | 2 × 2 KiB | Config v3 槽 A / 槽 B |
| `0x0801C000..0x0803FFFF` | 144 KiB | 出厂保护区，永不擦写 |

固件内唯一允许擦写的窗口是 `0x0801A000..0x0801BFFF`，由 `GwFlash_RangeWritable()` 在存储层和 STM32 驱动层各检查一次。新配置总是写入非活动槽，回读一致后才切换。写入中断（例如掉电）时继续使用旧槽；两个槽都无效时进入 `SAFE_UNCONFIGURED`。

## 构建与测试

```sh
python3 gateway/tools/build_gw.py        # 生成 gateway/build/<app>/<app>.{elf,bin,map} 和 SHA256SUMS.txt
python3 gateway/tools/verify_gw_elf.py   # 检查 Flash/RAM 边界、向量表、OTA 钩子、NOLOAD、角色标记和禁用符号
gcc -std=gnu11 -Wall -Wextra -Werror -fsanitize=address,undefined -Igateway/protocol \
    gateway/tests/test_gateway.c gateway/protocol/*.c -o gateway/build/test_gateway && gateway/build/test_gateway
python3 -m unittest discover -s gateway/tests -v
```

## Phase 0：标定与 USB OTA（Mac，Route A）

1. 标定，每颗 MCU 执行一次。工具会把 12 位序列号与角色绑定写入 `gateway/host/devices.json`，与已有绑定冲突时拒绝写入。V83 管理口为 `…2`，网关固件的单 CDC 口为 `…1`。

   ```sh
   python3 gateway/host/sanpo_gw_ota.py calibrate --port /dev/cu.usbmodem206C387F4B4B2 --role mcu1
   python3 gateway/host/sanpo_gw_ota.py calibrate --port /dev/cu.usbmodem2077308F4D4D2 --role mcu2
   ```

2. 升级（需要 dfu-util 0.11）：

   ```sh
   python3 gateway/host/sanpo_gw_ota.py flash --role mcu1 --bin gateway/build/mcu1_gateway/mcu1_gateway.bin
   python3 gateway/host/sanpo_gw_ota.py flash --role mcu2 --bin gateway/build/mcu2_collector/mcu2_collector.bin
   ```

   工具按以下顺序执行：
   1. 校验 `.bin` 不超过 106496 字节且向量表有效，并拒绝角色不符的镜像。
   2. 通过 `AT+VER` 核对序列号与角色，然后发送 OTA 请求（V83 基线发送文本 `AT+OTA\r\n`，网关固件发送带 `0xA5 0x5A + role` 的二进制 `ENTER_OTA` 由芯片侧二次核对角色）。
   3. 等待同一序列号的 ROM DFU 出现。
   4. 完整备份 256 KiB 为 `before.bin`。
   5. 把应用叠加到备份上，只按页写入应用部分。
   6. 回读完整 256 KiB 并逐字节比较，再核对 `0x0801C000` 以上区域的 SHA-256。
   7. 执行 `0x08000000:leave`（G0B1 返回 rc=74 视为正常）。
   8. 10 秒内等待管理口恢复，并再次用 `AT+VER` 验证。

   回读不一致时设备会停在 DFU，备份文件保留在 `gateway/host/backups/` 下。禁止全片擦除。

固件收到 OTA 请求（文本 `AT+OTA\r\n`，或带 `0xA5 0x5A` 魔数且角色匹配的二进制 `ENTER_OTA`）后，会等 ACK 的 USB IN 传输真正完成，再开始 100 ms 复位倒计时。主机断开时，1.5 s 后仍会进入 DFU。复位入口先把 D+（PA12）拉低：OTA 路径与 V83 相同，保持约 100 万个 NOP 后跳转 ROM；正常启动（含 ROM DFU `leave` 返回）先初始化 CAN，再保持 200 ms D+ 拉低后释放并初始化 USB，CAN 在复位后数毫秒内即开始监听。

## Phase 1：抓包

```sh
python3 gateway/host/sanpo_gw_cli.py --serial 206C387F4B4B identity
python3 gateway/host/sanpo_gw_cli.py --serial 206C387F4B4B status
python3 gateway/host/sanpo_gw_cli.py --serial 206C387F4B4B cfg-write my_config.json   # 写入后自动回读逐字节校验，并打印路由表
python3 gateway/host/sanpo_gw_cli.py --serial 206C387F4B4B cfg-read --out cfg.bin
python3 gateway/host/sanpo_gw_cli.py --serial 206C387F4B4B capture --duration 60 --ports 1,2,3,4 --out run1
python3 gateway/host/sanpo_gw_cli.py --serial 206C387F4B4B capture --duration 120 --trigger-id 0x123 --pre-ms 2000 --post-ms 3000 --out ev1
```

MCU1 的抓包包含 CAN1–CAN4，其中 CAN3/CAN4 经 SPI 转发并换算到 MCU1 时基。MCU2 的抓包只包含本地 CAN3/CAN4。输出为 `.jsonl` 和 Vector `.asc`，`--trigger-id` 在 Mac 端按事件前后窗口切片。`host/example_config.json` 只演示格式，其中的 ID 是占位值，不是已验证的车辆指纹。

## 已知限制

- 尚未上板验证：本次只完成编译、ELF 检查、原生单元测试与双 MCU 仿真、PTY 主机工具测试。
- MCU1 执行 `cfg-write` 时擦除 Flash 页，CPU 会停顿约 20–25 ms，期间 CAN1/CAN2 可能溢出 3 级 RX FIFO，溢出计入状态中的 `hw_lost`。
- 主从任一侧刚上电、SPI 尚未同步前，从机最多有 4 个批次可能丢失。

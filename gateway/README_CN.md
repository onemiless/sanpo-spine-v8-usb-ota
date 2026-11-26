# SANPO SPINE V8 双 STM32G0B1 网关（Phase 2：正向转发 + CAN ID 重映射 → C3）

`SANPO_USB_OTA/` 是已验证的 V83 恢复基线，本目录不修改其中任何文件，只在构建时只读引用其 ST HAL、CMSIS 和 USB Device Library 源码。网关固件为裸机超级循环 + HAL 中断 + DMA，不链接 `libloop_function_v8_g0.a`，不使用 FreeRTOS。固件版本 `V1.1.0 PHASE2`。

## 架构（按外壳丝印与实测序列号，车上无需改线）

| 端口 | MCU（序列号） | 外设 | Phase 2 行为 |
| --- | --- | --- | --- |
| CAN1（车侧） | MCU2 `206C387F4B4B` | FDCAN1 PB8/PB9 | 硬件 `FDCAN_MODE_BUS_MONITORING`，0-TX |
| CAN2（车侧） | MCU2 `206C387F4B4B` | FDCAN2 PB5/PB6 | 硬件 Bus Monitoring，0-TX |
| CAN3（车侧） | MCU1 `2077308F4D4D` | FDCAN1 PB8/PB9 | 硬件 Bus Monitoring，0-TX |
| CAN4（固定 C3 bus1） | MCU1 `2077308F4D4D` | FDCAN2 PB5/PB6 | Normal 模式，自动重发；**唯一可发送端口**，仅在 `FORWARD_ACTIVE` 下发送 |

- `mcu1_gateway`（`GW_MCU_ROLE=1`，SPI1 主机）：Config v4 A/B Flash、故障快照 A/B Flash、CAN1–CAN3 严格双射线路识别、正向路由 + ID 重映射 → CAN4、R1–R4 遥测、R5 黑匣子、R6 故障快照、USB 管理与抓包。
- `mcu2_collector`（`GW_MCU_ROLE=2`，SPI1 从机）：CAN1/CAN2 监听、Config RAM 镜像（`CFG_SYNC`/`CFG_ACK`）、SPI 选择性过滤、本地 Bus-Off/Error-Passive 上报与自动恢复、本地 USB 身份/状态/抓包/OTA。
- 时钟：HSE 8 MHz → PLL 60 MHz（SYSCLK 与 FDCAN 内核时钟），USB 由 HSI48 + CRS 提供；500 kbit/s Classic CAN，采样点 80%。

### 发送安全边界

- 车侧 CAN1/CAN2/CAN3 三重 0-TX：硬件监听模式；`GwCan_Init()` 拒绝以非监听模式初始化车侧端口；`GwTxGate_Allowed()` 对车侧端口恒为拒绝（任何 phase、任何模式）。
- `verify_gw_elf.py` 检查 `mcu2_collector.elf` 未链接任何 FDCAN 发送函数（`HAL_FDCAN_AddMessageToTx*` / `HAL_FDCAN_EnableTxBufferRequest`）；`mcu1_gateway.elf` 只允许链接 `HAL_FDCAN_AddMessageToTxFifoQ`（CAN4 专用）。
- CAN4 只在 `mode == FORWARD_ACTIVE` 时发送：有效 Config v4 + 线路 `IDENTIFIED`（CAN1–CAN3 严格双射）+ CAN4 非 Bus-Off。离开该模式时清空软件队列并中止硬件 TX FIFO 中的待发帧。
- 软件 64 帧队列在 3 级硬件 TX FIFO 之前；FIFO 连续 50 ms 无空位（C3 未应答）即中止待发帧并计入 `tx_drops`，避免把过期数据迟发给 C3。CAN4 Bus-Off 后 100 ms 自动恢复。
- 无反向发送：Config v4 校验器已支持反向规则与反向 `remap_id`，`GwRouter_MatchReverse()` 已有单元测试，但 Phase 2 闸门对所有车侧端口返回拒绝，固件也不调用反向路径。
- 无任何驾驶员监控 / NAG / DMS / ISA / R79 / 限速 / ULC / 连续 AP 绕过或伪造逻辑，无 GW331，无 Wi-Fi/BLE/Web/S3XY。

### Config v4（984 字节，`GWC4`，version 4）

每条 8 字节规则的保留字节 `p[6..7]` 现为 `remap_id`（`0` = 不重映射，`1..0x7FF` = C3 侧标准 ID）。

- 正向：`src` = `LOGICAL_BUS_1..3`，`dst` = `CAN4`（JSON 可写 `"C3"`），`dlc` 0 = 任意 1..8、1..8 = 精确匹配；车侧 `can_id` 在 C3 上以 `remap_id`（为 0 时用 `can_id`）发出，DLC 与 8 字节数据原样保留。
- 反向（Phase 3 预留，Phase 2 只校验不发送）：`src` = `CAN4`，`dst` = `LOGICAL_BUS_1..3`，`dlc` 必须 1..8；C3 上的 `remap_id`（为 0 时用 `can_id`）翻译成车侧 `can_id`。
- 静态校验：`remap_id > 0x7FF` 拒绝；正向 C3 输出 ID 唯一（`FWD_OUT_COLLISION`）；同一 `(src, can_id)` 只允许不同的非零精确 DLC（`FWD_CONFLICT`）；反向 C3 输入 ID 唯一（`REV_MULTI_EXIT`）；同一 C3 ID 不能既是正向输出又是反向输入（`LOOP`）；`expected_port_map` 每项为 `NONE` 或互不相同的 `CAN1..CAN3`。主机 `gw_proto.validate_config()` 与固件逐条一致，`cfg-write` 在发送前先本地校验。

### 线路识别（严格双射）

`LOGICAL_BUS_1..3` 通过排他指纹 `(logical_bus, can_id, exact_dlc)` 映射到 `CAN1..CAN3`。每个端口按指纹计数（饱和 255）：

- 任一端口出现两个逻辑总线的任何命中 → `AMBIGUOUS`（失败即关闭，锁存）。
- 两个端口命中同一逻辑总线 → `AMBIGUOUS`，且先于“缺失”判定，静默端口不会掩盖冲突。
- 资格：逻辑总线 b 配置了 `n` 个指纹时，端口须看到至少 `min(3, n)` 个不同指纹、每个至少 `n >= 2 ? 2 : 1` 帧，否则视为未就绪 → `INCOMPLETE`（2 s 后重新监听）。单帧误命中不能让总线通过识别。
- 三端口严格双射且与 `expected_port_map` 一致 → `IDENTIFIED`（`map_epoch` 加 1）；不一致 → `MISMATCH`。任一车侧端口 Bus-Off 时 `map_epoch` 加 1 并从头重新识别。

### SPI1 链路与选择性过滤

每次固定 256 字节全双工，最多 12 帧，CRC-16，Go-Back-N（窗口 4），积压时轮询间隔 500 µs。两侧 SPI 环形缓冲均为 512 帧。实车 CAN1（1,038 fps）+ CAN2（2,255 fps）= 3,293 fps：

- MCU1 的 USB 抓包包含 CAN1 或 CAN2 时，主机在 SPI 头置 `GW_SPI_FLAG_CAPTURE_ALL (0x02)`，MCU2 转发全部帧。
- 否则（且 MCU2 已有有效配置镜像）MCU2 只转发 ID 在指纹表或正向规则中的帧（2048 位位图，O(1)），稳态 SPI 负载降到约 500 fps；此时 MCU1 状态中的 `rx_frames.CAN1/CAN2` 只统计经 SPI 到达的帧。
- MCU2 主循环每次最多处理 16 帧，每批之后以及 `GwMgmt_Process()` 前后都调用 `GwSpiLink_SlaveService()`，及时重装 DMA，消除晚重装引起的重传。

### 诊断（MCU1）

- R1–R4 遥测（`GET_TELEMETRY 0x04`）：缓存配置中前 24 条正向规则（按配置顺序）对应帧的最新原始数据、时间与计数。车辆 ID 只存在于 JSON 配置中，固件 `.c/.h` 不硬编码车辆 ID。
- R5 黑匣子（`BLACKBOX_CTRL 0x05` / `BLACKBOX_READ 0x06`）：512 帧 RAM 环，记录指纹/正向规则 ID 的车侧帧（无论 C3 是否在线）；Bus-Off 或线路 `AMBIGUOUS`/`MISMATCH` 时自动冻结，也可手动冻结/恢复/清空，分块读出。
- R6 故障快照（`GET_FAULTS 0x07`）：`0x0801A000`（A）/ `0x0801A800`（B）双槽，魔数 + 单调代数 + CRC-32，读取经 AN4894 ECCD NMI 恢复；故障上升沿保存原因、运行时间、`map_epoch`、线路状态、Bus-Off/Error-Passive 掩码、SPI 错误、丢帧、FIFO 溢出与最后 8 帧黑匣子记录。至多每 60 s 写一次 Flash（写失败同样计入限速，不会紧循环重试）。
- 双 LED（仅故障闪烁）：正常健康状态（含 C3 offroad / 未连接）两颗 LED 均切为模拟高阻（Analog Hi-Z）完全熄灭；开机 3 s 后仍无 SPI 对端或处于未配置态时 LED2（PC5）1.5 Hz 慢闪；Bus-Off 或线路识别 `AMBIGUOUS`/`MISMATCH` 时 LED1（PA3）与 LED2（PC5）同步 5 Hz 快闪。

## Flash 分区

| 地址 | 大小 | 用途 |
| --- | --- | --- |
| `0x08000000..0x08019FFF` | 104 KiB | 应用，链接脚本硬上限 `0x0801A000` |
| `0x0801A000` / `0x0801A800` | 2 × 2 KiB | R6 故障/Bus-Off 快照槽 A / 槽 B（MCU1） |
| `0x0801B000` / `0x0801B800` | 2 × 2 KiB | Config v4 槽 A / 槽 B（MCU1） |
| `0x0801C000..0x0803FFFF` | 144 KiB | 出厂保护区，永不擦写 |

固件内唯一允许擦写的窗口是 `0x0801A000..0x0801BFFF`，由 `GwFlash_RangeWritable()` 在存储层和 STM32 驱动层各检查一次。新配置总是写入非活动槽，回读一致后才切换。写入中断（例如掉电）时继续使用旧槽；两个槽都无效时进入 `SAFE_UNCONFIGURED`。

## 构建与测试

```sh
python3 gateway/tools/build_gw.py        # 生成 gateway/build/<app>/<app>.{elf,bin,map} 和 SHA256SUMS.txt
python3 gateway/tools/verify_gw_elf.py   # Flash/RAM 边界、向量表、OTA 钩子、NOLOAD、角色标记、禁用符号、MCU2 零 FDCAN TX
gcc -std=gnu11 -Wall -Wextra -Werror -Wshadow -Wconversion -fsyntax-only -Igateway/protocol gateway/protocol/*.c
gcc -std=gnu11 -Wall -Wextra -Werror -fsanitize=address,undefined -Igateway/protocol \
    gateway/tests/test_gateway.c gateway/protocol/*.c -o gateway/build/test_gateway && gateway/build/test_gateway
python3 -m unittest discover -s gateway/tests -v
```

## Phase 0：标定与 USB OTA（Mac，Route A）

1. 标定，每颗 MCU 执行一次。工具会把 12 位序列号与角色绑定写入 `gateway/host/devices.json`，与已有绑定冲突时拒绝写入。V83 管理口为 `…2`，网关固件的单 CDC 口为 `…1`。

   ```sh
   python3 gateway/host/sanpo_gw_ota.py calibrate --port /dev/cu.usbmodem2077308F4D4D2 --role mcu1
   python3 gateway/host/sanpo_gw_ota.py calibrate --port /dev/cu.usbmodem206C387F4B4B2 --role mcu2
   ```

   从 Phase 1 临时角色（`206C…`=MCU1、`2077…`=MCU2）迁移到 Phase 2 物理角色时必须显式加 `--allow-role-change`（calibrate 与 flash 都要），**并且务必先刷 `mcu2`（`206C387F4B4B`，SPI1 从机）再刷 `mcu1`（`2077308F4D4D`，SPI1 主机）**，确保迁移期间绝不会出现双 SPI1 主机同时推挽输出争抢总线。不加 `--allow-role-change` 时角色不符一律拒绝；加了之后序列号、104 KiB 上限、256 KiB 备份与回读、出厂区 SHA-256 以及刷写后的角色核对仍全部执行。`calibrate --allow-role-change` 会把该角色原来绑定的另一块板解绑，需随后为其标定新角色：

   ```sh
   python3 gateway/host/sanpo_gw_ota.py calibrate --port /dev/cu.usbmodem206C387F4B4B1 --role mcu2 --allow-role-change
   python3 gateway/host/sanpo_gw_ota.py calibrate --port /dev/cu.usbmodem2077308F4D4D1 --role mcu1 --allow-role-change
   # 必须先刷从机 mcu2（206C387F4B4B），再刷主机 mcu1（2077308F4D4D）
   python3 gateway/host/sanpo_gw_ota.py flash --role mcu2 --bin gateway/build/mcu2_collector/mcu2_collector.bin --allow-role-change
   python3 gateway/host/sanpo_gw_ota.py flash --role mcu1 --bin gateway/build/mcu1_gateway/mcu1_gateway.bin --allow-role-change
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

## 抓包、配置与诊断（Mac）

```sh
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D identity
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D status      # mode、line_state、port_of_bus、forwarded、remapped、tx_drops
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D cfg-write gateway/host/hw4_modely_2024_config.json
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D cfg-read --out cfg.bin
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D capture --duration 60 --ports 1,2,3,4 --out run1
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D capture --duration 120 --trigger-id 0x123 --pre-ms 2000 --post-ms 3000 --out ev1
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D telemetry
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D blackbox --freeze --out bb1   # 也可 --resume / --clear
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D faults
```

`cfg-write` 先本地静态校验，写入后自动回读逐字节比对，并打印路由表（重映射显示为 `0x24A -> C3:0x64A`）。MCU1 抓包包含 CAN1–CAN4（CAN1/CAN2 经 SPI 并换算到 MCU1 时基）；MCU2 抓包只含本地 CAN1/CAN2。输出为 `.jsonl` 与 Vector `.asc`。

### 2024 HW4 Model Y 配置

`host/hw4_modely_2024_config.json`：`expected_port_map` 全部 `NONE`（CAN1–CAN3 全自动识别）；24 条排他指纹（Chassis / Vehicle / Party 各 8 条）；正向只读白名单，用 `remap_id` 消除实车跨总线 ID 冲突（`0x24A`、`0x399`、`0x219`、`0x25D`、`0x32B`）；无反向规则，无绕过/伪造规则。`_pending_bus_dlc` 列出的 ID 尚缺逻辑总线/DLC，不会被编码，补充前需对照抓包确认。`host/example_config.json` 只演示格式。

## 已知限制

- 尚未上板验证：本次只完成交叉编译、ELF 检查、原生单元测试（ASan + UBSan）与双 MCU 仿真、PTY 主机工具测试。
- MCU1 写配置或故障快照时擦除 Flash 页，CPU 停顿约 20–25 ms，期间 CAN3/CAN4 可能溢出 3 级 RX FIFO（计入 `hw_lost`），CAN4 转发暂停；故障快照至多每 60 s 一次。
- C3 未连接时 CAN4 无 ACK 进入 Error Passive（不是 Bus-Off），模式仍可为 `FORWARD_ACTIVE`，待发帧每 50 ms 被中止并计入 `tx_drops`。
- 主从任一侧刚上电、SPI 尚未同步前，从机最多有 4 个批次可能丢失；选择性过滤生效前（MCU2 尚无配置镜像）转发全部帧。

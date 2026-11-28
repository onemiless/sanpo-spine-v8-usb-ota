# SANPO SPINE V8 双 STM32G0B1 网关（Phase 3：受控单出口反向发送 + 同总线双向 + 反向 remap_id）

`SANPO_USB_OTA/` 是已验证的 V83 恢复基线，本目录不修改其中任何文件，只在构建时只读引用其 ST HAL、CMSIS 和 USB Device Library 源码。网关固件为裸机超级循环 + HAL 中断 + DMA，不链接 `libloop_function_v8_g0.a`，不使用 FreeRTOS。固件版本 `V1.2.6 PHASE3`。

## 架构（仓库配置与预期端口）

| 端口 | MCU（序列号） | 外设 | Phase 3 行为 |
| --- | --- | --- | --- |
| CAN1（车侧） | MCU2 `206C387F4B4B` | FDCAN1 PB8/PB9 | 上电硬件 `FDCAN_MODE_BUS_MONITORING`；仅当它是反向规则出口且处于 `BIDIR_ACTIVE` 时切到 Normal |
| CAN2（车侧） | MCU2 `206C387F4B4B` | FDCAN2 PB5/PB6 | 同上 |
| CAN3（车侧） | MCU1 `2077308F4D4D` | FDCAN1 PB8/PB9 | 同上 |
| CAN4（固定 C3 bus1） | MCU1 `2077308F4D4D` | FDCAN2 PB5/PB6 | Normal 模式，自动重发；在 `FORWARD_ACTIVE` / `BIDIR_ACTIVE` 下发送正向帧 |

模式：`SAFE_UNCONFIGURED`(0) → `SAFE_LISTEN`(1) → `FORWARD_ACTIVE`(2)：有效配置 + 线路 `IDENTIFIED` + 所有端口非 Bus-Off → `BIDIR_ACTIVE`(3)：再加配置 `reverse_tx_enabled` 且 MCU2 配置镜像哈希与 MCU1 一致（`GwSpiMaster_CfgSynced`）。正向路径在 `FORWARD_ACTIVE` 与 `BIDIR_ACTIVE` 下都工作。

- `mcu1_gateway`（`GW_MCU_ROLE=1`，SPI1 主机）：Config v4 A/B Flash、故障快照 A/B Flash、CAN1–CAN3 严格双射线路识别、正向路由 + ID 重映射 → CAN4、反向路由 CAN4 → CAN3（本地）/ CAN1、CAN2（SPI `REV_TX` 下行到 MCU2）、R1–R4 遥测、R5 黑匣子（反向发送帧以 `GW_FRAME_FLAG_TX` 标记）、R6 故障快照、USB 管理与抓包。
- `mcu2_collector`（`GW_MCU_ROLE=2`，SPI1 从机）：CAN1/CAN2 监听、Config RAM 镜像（`CFG_SYNC`/`CFG_ACK`）、SPI 选择性过滤、对 MCU1 下发的每一帧反向帧做零信任独立复核后在 CAN1/CAN2 发送、本地 Bus-Off/Error-Passive 上报与自动恢复、本地 USB 身份/状态/抓包/OTA。
- 时钟：HSE 8 MHz → PLL 60 MHz（SYSCLK 与 FDCAN 内核时钟），USB 由 HSI48 + CRS 提供；500 kbit/s Classic CAN，采样点 80%。

### 发送安全边界

- 车侧端口最小权限：CAN1/CAN2/CAN3 **全部以硬件 Bus Monitoring 初始化**（`GwCan_Init()` 拒绝以非监听模式初始化车侧端口）。`GwCan_SetCarTxMode()` 只把 `GwRouter_CarTxNeededMask()` 中的端口（`BIDIR_ACTIVE` + `reverse_tx_enabled` + 有效端口映射下的反向规则出口）切到 Normal（自动重发），其余端口始终监听；撤销 `BIDIR_ACTIVE` 时，发送循环清空反向队列、请求取消硬件待发帧，并切回 Bus Monitoring。
- 软件 TX 闸门 `GwTxGate_Allowed(phase, mode, port)`：phase < 2 全拒绝；phase 2 只允许 CAN4 + `FORWARD_ACTIVE`；phase ≥ 3 时 CAN4 允许 `FORWARD_ACTIVE`/`BIDIR_ACTIVE`，车侧端口**只**允许 `BIDIR_ACTIVE`。`GwCan_Transmit()`/`GwCan_TxFree()` 在两颗 MCU 上都要求 `!monitoring && !bus_off && 闸门放行`。
- 两颗 MCU 只链接 `HAL_FDCAN_AddMessageToTxFifoQ`（及 `HAL_FDCAN_AbortTxRequest`），`verify_gw_elf.py` 检查不链接任何其他 FDCAN TX API，并检查 `GwCan_SetCarTxMode`、`GwTxGate_Allowed` 及反向安全检查已链接。
- CAN4 正向：软件 64 帧队列在 3 级硬件 TX FIFO 之前；硬件 50 ms 无进展即中止并清空队列，超过 50 ms 的帧不发，计入 `tx_drops`。
- 反向（C3 → 车）：
  - MCU1 只在 `BIDIR_ACTIVE` 下运行 `GwRouter_MatchReverse()`：配置标志、闸门、端口映射有效、C3 ID 与精确 DLC 匹配、非扩展帧、非远程帧、来源必须是 CAN4；输出 ID = 规则 `can_id`，DLC/数据/时间戳原样保留。每条反向规则限速 ≤ 100 Hz（`GW_REV_MIN_INTERVAL_US = 10000`）。
  - 目标 CAN3：进入 32 帧本地队列，超过 100 ms（`GW_REV_MAX_AGE_US`）的帧丢弃，硬件 20 ms 无进展即中止。目标 CAN1/CAN2：进入 32 帧 SPI 反向队列，经 `GW_SPI_MSG_REV_TX` 下发。
  - **MCU2 六道零信任闸门**（任一不满足即拒绝，计入 `rev_rejected`；过期计入 `rev_drops`）：
    1. `GwRouter_VerifyCarTx()`：本地镜像 `reverse_tx_enabled`、闸门放行、`port_of_bus` 是 CAN1..CAN3 双射且与 `expected_port_map` 一致、存在 `(dst = 该端口的逻辑总线, can_id, 精确 dlc)` 的反向规则、非扩展/非远程帧；
    2. MCU1 头部 `config_hash` == 本地镜像哈希；
    3. MCU1 `map_epoch > 0`；
    4. MCU1 在线（250 ms 内有有效 SPI 帧）；
    5. 帧龄 ≤ 100 ms（`now_us + time_offset_us` 换算到 MCU1 时基）；
    6. 目标端口非 Bus-Off 且已不在监听模式。
    通过后进入每端口 32 帧队列，硬件 20 ms 无进展即中止。
- 无任何驾驶员监控 / NAG / DMS / ISA / R79 / 限速 / ULC / 连续 AP 绕过或伪造逻辑，无 GW331，无 Wi-Fi/BLE/Web/S3XY。车侧发送 ID 由现有 Config v4 规则提供。

### Config v4（984 字节，`GWC4`，version 4，布局不变）

每条 8 字节规则的 `p[6..7]` 为 `remap_id`（`0` = 不重映射，`1..0x7FF` = C3 侧标准 ID）。偏移 12 的 `flags`（u16）：`bit0 = GW_CFG_FLAG_ENABLE_REVERSE_TX`，其余位必须为 0（否则 `RESERVED`）。JSON 可选 `"reverse_tx_enabled": true/false`，缺省 `false` → `flags = 0`，与 Phase 2 的 JSON 和二进制镜像逐字节兼容。

- 正向：`src` = `LOGICAL_BUS_1..3`，`dst` = `CAN4`（JSON 可写 `"C3"`），`dlc` 0 = 任意 1..8、1..8 = 精确匹配；车侧 `can_id` 在 C3 上以 `remap_id`（为 0 时用 `can_id`）发出，DLC 与 8 字节数据原样保留。
- 反向：`src` = `CAN4`，`dst` = `LOGICAL_BUS_1..3`，`dlc` 必须精确 1..8，`can_id` 1..0x7FF，`remap_id` ≤ 0x7FF；C3 上的 `remap_id`（为 0 时用 `can_id`）翻译成车侧 `can_id`。
- 静态校验（`GwConfig_Validate()` 与主机 `gw_proto.validate_config()` 逐条一致，`cfg-write` 发送前先本地校验）：`remap_id > 0x7FF` 拒绝；正向 C3 输出 ID 唯一（`FWD_OUT_COLLISION`）；同一 `(src, can_id)` 只允许不同的非零精确 DLC（`FWD_CONFLICT`）；反向 C3 输入 ID 唯一，一个 C3 ID 只有一个出口（`REV_MULTI_EXIT`）；`expected_port_map` 每项为 `NONE` 或互不相同的 `CAN1..CAN3`。
- **同总线双向规则**：正向 `f` 与反向 `r` 共用同一 C3 ID 时，**仅当** `f.src == r.dst && f.can_id == r.can_id`（同一逻辑车总线、同一车侧 ID）才允许——STM32 FDCAN 不会把自己发出的帧收进 RX FIFO0，不会形成回环；否则（不同总线或不同车侧 ID）一律 `LOOP` 拒绝。

### 线路识别（严格双射）

`LOGICAL_BUS_1..3` 通过排他指纹 `(logical_bus, can_id, exact_dlc)` 映射到 `CAN1..CAN3`。每个端口按指纹计数（饱和 255）：

- 任一端口出现两个逻辑总线的任何命中 → `AMBIGUOUS`（失败即关闭，完整新窗口通过后恢复）。
- 两个端口命中同一逻辑总线 → `AMBIGUOUS`，且先于“缺失”判定，静默端口不会掩盖冲突。
- 资格：逻辑总线 b 配置了 `n` 个指纹时，端口须看到至少 `min(3, n)` 个不同指纹、每个至少 `n >= 2 ? 2 : 1` 帧，否则视为未就绪 → `INCOMPLETE`（2 s 后重新监听）。单帧误命中不能让总线通过识别。
- 三端口严格双射且与 `expected_port_map` 一致 → `IDENTIFIED`（`map_epoch` 加 1）；不一致 → `MISMATCH`。车侧 Bus-Off 或已识别端口收到其他总线的排他指纹时撤销映射并重新识别。静默期间不撤销已经确认的映射。

### SPI1 链路与选择性过滤

每次固定 256 字节全双工（7.5 MHz，约 275 µs），最多 12 帧，CRC-16（固件用 G0 硬件 CRC 单元，与软件表逐字节一致），Go-Back-N（窗口 4）；每笔传输完成后固定空闲 500 µs 再发下一笔，保证 MCU2 的回包准备窗口。MCU1 侧 CRC/DMA 传输错误共用连续 100 次的容限计数；MCU2 侧单次 SPI 异常立即作废反向队列并由软件门禁拦截发送，但车端口保持 80 ms 才重新初始化回总线监听（主控有效报文明确退出 BIDIR 时立即降级）。两侧 SPI 环形缓冲均为 512 帧。

Phase 3 头部扩展（不增加任何额外传输）：主机头部字节 31 = `map_ports`（`port_of_bus[0..2]` 各 2 bit：`p0 | p1 << 2 | p2 << 4`，每次传输都发送）；从机头部字节 30 = `GW_SPI_SLAVE_FLAG_TX_A/TX_B`（CAN1/CAN2 处于 Normal 模式），字节 31 = `rev_ack_seq`。`GW_SPI_MSG_REV_TX = 4`（仅主机 → 从机）：载荷 `rev_seq u8 (1..255) | 0 | count (1..12) × 18 B`。停等协议、**至多一次**投递：从机对重复的 `rev_seq` 只回 ACK 不再入队（CRC 重传绝不会让车上收到重复帧）；主机在 `rev_ack_seq == rev_seq` 前每次传输重发在途批次，批次内帧超过 100 ms 或模式离开 `BIDIR_ACTIVE` 时立即丢弃；新 `rev_seq` 取从机最后 ACK + 1（跳过 0），保证与从机记录不同。从机头部 `mode != BIDIR_ACTIVE` 的 `REV_TX` 计入 `rev_rejected` 丢弃。

实车 CAN1（1,038 fps）+ CAN2（2,255 fps）= 3,293 fps：

- MCU1 的 USB 抓包包含 CAN1 或 CAN2 时，主机在 SPI 头置 `GW_SPI_FLAG_CAPTURE_ALL (0x02)`，MCU2 转发全部帧。
- 否则（且 MCU2 已有有效配置镜像）MCU2 转送指纹表或正向规则中的 ID（2048 位位图，O(1)），以及 T2CAN 只读观测所需的内部帧，稳态 SPI 负载降到约 500 fps；此时 MCU1 状态中的 `rx_frames.CAN1/CAN2` 只统计经 SPI 到达的帧。
- MCU2 主循环每次最多处理 16 帧，每批之后以及 `GwMgmt_Process()` 前后都调用 `GwSpiLink_SlaveService()`，及时重装 DMA，消除晚重装引起的重传。

### 诊断（MCU1）

- R1–R4 遥测（`GET_TELEMETRY 0x04`）：缓存配置中前 24 条正向规则（按配置顺序）对应帧的最新原始数据、时间与计数。R1–R4 的 ID 来自 JSON 配置，T2CAN 只读观测使用独立的内部过滤。
- R5 黑匣子（`BLACKBOX_CTRL 0x05` / `BLACKBOX_READ 0x06`）：512 帧 RAM 环，记录指纹/正向规则 ID 的车侧帧（无论 C3 是否在线）；Bus-Off 或线路 `AMBIGUOUS`/`MISMATCH` 时自动冻结，也可手动冻结/恢复/清空，分块读出。
- R6 故障快照（`GET_FAULTS 0x07`）：`0x0801A000`（A）/ `0x0801A800`（B）双槽，魔数 + 单调代数 + CRC-32，读取经 AN4894 ECCD NMI 恢复；固件只读上报已存的快照；故障上升沿只冻结 RAM 黑匣子，不再写 Flash（避免在总线仍有流量时擦页停顿 CPU）。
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
python3 gateway/tools/verify_gw_elf.py   # Flash/RAM 边界、向量表、OTA 钩子、NOLOAD、角色标记、禁用符号、仅 TxFifoQ 发送 API
gcc -std=gnu11 -Wall -Wextra -Werror -Wshadow -Wconversion -fsyntax-only -Igateway/protocol gateway/protocol/*.c
gcc -std=gnu11 -Wall -Wextra -Werror -fsanitize=address,undefined -Igateway/protocol \
    gateway/tests/test_gateway.c gateway/protocol/*.c -o gateway/build/test_gateway && gateway/build/test_gateway
python3 -m unittest discover -s gateway/tests -v
```

### CAN1 故障诊断与隔离

MCU2 在 RAM 中各保留本次上电首次 error-passive 和首次 bus-off 的时间、PSR、ECR 和当时仍待发的硬件槽位 ID。读取不会清除记录，重启会清除。待发 ID 只能说明该帧在队列中。

```sh
python3 gateway/host/sanpo_gw_cli.py --serial 206C387F4B4B can1-errors
```

MCU1 已确认映射且 SPI 配置同步时，任意单口（CAN1/CAN2/CAN3）bus-off 进入 `PORT_ISOLATED`。清掉原 CAN4 待发队列后，健康端口继续正向转发；隔离口在硬件退出 bus-off 并静默稳定 50 ms 后恢复只读转发，并在两秒识别窗口内重新满足原指纹条件后才重新开放反向发送（`BIDIR_ACTIVE`）。出现相矛盾的指纹、第二个故障端口、CAN4 bus-off 或失去配置同步时，撤销保留映射并重跑全盘识别。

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

   若 MCU2 应答后 DFU 不枚举，已校准的双网关可在 MCU2 的 flash 命令后附加 `--park-mcu1`。先释放 Studio 的管理口。工具临时让 MCU1 进入 ROM，验证 MCU2 上 SPI 已静默，再按序列号刷 MCU2；结束或刷写报错时让 MCU1 返回原应用。此过程会短暂停止网关转发，请在隔离台架使用。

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

固件收到 OTA 请求（文本 `AT+OTA\r\n`，或带 `0xA5 0x5A` 魔数且角色匹配的二进制 `ENTER_OTA`）后，会等 ACK 的 USB IN 传输真正完成，再开始 100 ms 复位倒计时。ACK 尚未完成且 USB 断开或重新枚举时，允许从请求起 1.5 s 后进入 DFU。复位入口先把 D+（PA12）拉低：OTA 路径与 V83 相同，保持约 100 万个 NOP 后跳转 ROM；正常启动（含 ROM DFU `leave` 返回）先初始化 CAN，再在主循环中非阻塞地保持 200 ms D+ 拉低后释放并初始化 USB（期间 CAN 环形缓冲照常排空），CAN 在复位后数毫秒内即开始监听。

## 抓包、配置与诊断（Mac）

```sh
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D identity
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D status      # mode、line_state、port_of_bus、forwarded、remapped、tx_drops、rev_*、car_tx_ports
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D cfg-write gateway/host/hw4_modely_2024_config.json
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D cfg-read --out cfg.bin
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D capture --duration 60 --ports 1,2,3,4 --out run1
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D capture --duration 120 --trigger-id 0x123 --pre-ms 2000 --post-ms 3000 --out ev1
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D telemetry
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D blackbox --freeze --out bb1   # 也可 --resume / --clear
python3 gateway/host/sanpo_gw_cli.py --serial 2077308F4D4D faults
```

`cfg-write` 先本地静态校验，写入后自动回读逐字节比对，并打印路由表（重映射显示为 `0x24A -> C3:0x64A`）与反向发送开关；`reverse_tx_enabled = true` 时在 stderr 给出提示。`GET_STATUS` 载荷扩展到 88 字节（前 71 字节不变）：`rev_forwarded`、`rev_remapped`、`rev_drops`、`rev_rejected`（u32）与 `car_tx_mask`（bit1..3 = CAN1..CAN3 处于 Normal 模式；MCU1 汇总三个车侧端口）。帧记录 ID 的 bit29 标记网关发送方向（`.asc` 中显示为 `Tx`）。MCU1 抓包包含 CAN1–CAN4（CAN1/CAN2 经 SPI 并换算到 MCU1 时基）；MCU2 抓包只含本地 CAN1/CAN2。输出为 `.jsonl` 与 Vector `.asc`。

### 可视化配置页面（SANPO Gateway Studio）

`host/sanpo_gw_studio.html` 是单文件网页（内联 CSS/JS，零依赖、零 CDN，可完全离线），中文界面同时适配手机（360–430 px）与桌面（≥ 1024 px）。功能：状态总览（模式、线路识别映射、车侧 CAN1–CAN3 是“硬件只听 0-TX”还是“反向发送已启用”、正向/反向/丢弃/SPI 计数、Bus-Off / Error-Passive）、规则编辑（每次修改都运行与固件一致的 Phase 3 静态校验，指出出错规则与原因，校验不通过禁止写入；`remap_id` 一键自动避冲突；写入后 984 B 逐字节回读核验）、总线扫描（在线 `SET_CAPTURE` 或离线导入 `.jsonl`，跨总线冲突 ID 标红，一键加入正向转发并自动填无冲突 `remap_id`）、指纹表、R1–R6 诊断。网页只使用现有 USB CDC 二进制协议，不包含 OTA/DFU。三种连接方式：

- **桌面 Chrome / Edge（Mac / Windows / Linux）**：直接双击打开 `sanpo_gw_studio.html`，点「USB 串口直连」，通过 Web Serial 连接网关（VID 0x1209 / PID 0x2324），免安装。
- **Android 手机**：USB-C OTG 线接网关，用 Chrome 打开同一页面，点「WebUSB 直连」，免装 App。
- **本地 / 局域网桥接**（macOS Safari、iPhone 等不支持 Web Serial / WebUSB 的浏览器）：

```sh
python3 gateway/host/sanpo_gw_studio.py          # http://127.0.0.1:8765，只本机可访问
python3 gateway/host/sanpo_gw_studio.py --lan    # 监听 0.0.0.0 并打印局域网地址，手机连同一 Wi-Fi 打开即可
```

桥接只用 Python 3 标准库（复用 `gw_proto.py` / `sanpo_gw_cli.py`），只提供身份、状态、配置读写（先本地校验，写后回读核验）、抓包、遥测、黑匣子、故障接口，**永不提供 OTA / DFU / shell**。`--lan` 模式没有登录认证，同一网络内任何人都能访问，仅在可信网络中使用。iOS 浏览器无法直连 USB，没有桥接时仍可离线编辑并导出配置 JSON。

**T2CAN 页签**提供五项只读观测和功能可用性。直接访问网页或本机桥接，在 MCU1 上点击「读取状态」。CLI 使用 `sanpo_gw_cli.py --port <MCU1-CDC> t2can`。功能对照、回退说明和验证记录见 [T2CAN 集成报告](T2CAN_INTEGRATION_CN.md)。

### 2024 HW4 Model Y 配置

`host/hw4_modely_2024_config.json`（`revision 4`）：`reverse_tx_enabled: true`；`expected_port_map` = `["CAN1", "CAN2", "CAN3"]`（Chassis=CAN1、Vehicle=CAN2、Party=CAN3，接线不符时为 `MISMATCH`，绝不开始反向发送）；24 条排他指纹（Chassis / Vehicle / Party 各 8 条）；41 条正向白名单，用 `remap_id` 消除实车跨总线 ID 冲突（`0x24A`、`0x399`、`0x219`、`0x25D`、`0x32B`）；rev 4 在原 38 条正向规则之后追加 3 条 Chassis（`LOGICAL_BUS_1`）→ C3 只读诊断规则：`0x5D9` DAS_carLog、`0x389` DAS_status2（只取 Chassis，避免与 Party 重复）、`0x5E9` APP_alertLog（均 DLC 8，无 remap），前 24 条遥测槽位不变，共 44 条规则（上限 96）；3 条 dev-sp-npu Bus 1 反向规则 C3 → `LOGICAL_BUS_2`：`0x679`（DLC 7）、`0x249`（DLC 4）、`0x3C2`（DLC 8），均与对应正向规则构成同总线双向对。因此只有 CAN2（MCU2 FDCAN2）会在 `BIDIR_ACTIVE` 下离开监听模式，CAN1/CAN3 始终 0-TX。无绕过/伪造规则。`host/example_config.json` 只演示格式。

## 已知限制

- 尚未上板验证：本次只完成交叉编译、ELF 检查、原生单元测试（ASan + UBSan）与双 MCU 仿真、PTY 主机工具测试。
- MCU1 写配置时擦除 Flash 页，CPU 停顿约 20–25 ms，期间 CAN3/CAN4 可能溢出 3 级 RX FIFO（计入 `hw_lost`），CAN4 转发暂停。`FEATURE_SETTINGS` 立即在 RAM 生效，所有总线（含本机发送）连续静默 3 s 后才落盘（应答中的 generation 在落盘后才递增）。
- C3 未连接时 CAN4 无 ACK 进入 Error Passive（不是 Bus-Off），模式仍可为 `FORWARD_ACTIVE`/`BIDIR_ACTIVE`，待发帧每 50 ms 被中止并计入 `tx_drops`。
- 车侧端口在 Normal 模式下会对总线上的帧发送 ACK，并参与错误帧；这是反向发送的必然代价，因此只对反向规则出口端口开启，且仅在 `BIDIR_ACTIVE` 期间。模式切换会重新初始化该 FDCAN，期间（微秒级）可能丢失该端口 RX FIFO 中的帧。
- 反向停等协议每批次至少占两次 SPI 传输（约 2 ms），容量远高于 3 条规则 × 100 Hz 的上限。
- 主从任一侧刚上电、SPI 尚未同步前，从机最多有 4 个批次可能丢失；选择性过滤生效前（MCU2 尚无配置镜像）转发全部帧。

### 将底盘 GPS 转发到 C3

`host/ch_gps_forward_rules.json` 包含两条 CH → C3 正向规则。`0x309/8` 携带经纬度与水平精度，`0x2F8/8` 携带 GPS 地速、航向和 HDOP。两条规则均从 Chassis 取原始载荷，使用原 ID。Vehicle 上重复的 `0x309` 不参与转发。

从 Studio 导出当前配置为 `current.json`。若尚无这两条规则，在仓库根目录生成可导入 Studio 的完整配置：

```sh
jq --slurpfile gps gateway/host/ch_gps_forward_rules.json '.rules += $gps[0]' current.json > current-with-gps.json
```

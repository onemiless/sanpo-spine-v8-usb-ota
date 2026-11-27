# SANPO 的 T2CAN 集成

## 本地基线与授权

SANPO 从 `master` 的 `12cff43564d888983fc3aab6488916981bff788a` 开始。当前追踪分支为 `origin/master`。保留原有未跟踪的备份、抓包和 Studio 副本。

T2CAN 参考目录为 `/Users/mile/kimi/esp32`。该目录无 Git 元数据。入口文件名含 `v3.29.1`，实际 `FW_VERSION` 为 `v3.30.2-BLE331Z-C3-M2`。以下是本地文件 SHA-256。参考工程根目录的 `LICENSE.txt` 为 GNU GPL v3。SANPO 新增 C 和网页代码依据报文定义和接口行为独立编写，引用来源列在下表，未复制参考代码、HTML、图片或字体。

| 参考文件 | SHA-256 |
| --- | --- |
| `LICENSE.txt` | `8ceb4b9ee5adedde47b31e975c1d90c73ad27b6b165a1dcd80c7c545eb65b903` |
| `T2CAN-Universal-v3.29.1-LP_YL.ino` | `c889d936fb93b68a6ede025d3f8664441a12b9ef74cfce3759e29a82aa22e4b6` |
| `can_runtime.h` | `d1667b2b453c5c1a4858f8e8549ef199fdb7829a45dbd2e8a5d6cc127226d233` |
| `vehicle_logic.h` | `95ea691a90966fefcc245fd0e8d6e77973e187a26307f38c38fc221aa8762aaa` |
| `vehicle_profile.h` | `81178314bbc42103124b62b5975137b64c3636e48d383e1dd1dc9ed263561fcc` |
| `web_api.h` | `145232689cc374bfaa7c5108de5a7ddee355ee4cdfa0abb54b6d826e5895b11b` |
| `dashboard_source.html` | `f44ae7aacc65f086f08b411bdc70254627ed49b5d7675f8a791a3d087e774005` |
| `preheat_runtime.h` | `fc5222f64bd848c8046dae70d4eb59c9e356238362ea252af8e76243aa167bd4` |
| `preheat_pure.h` | `53ca5764162ddfc6b1e167b80c4381de0cd72e54e2a1fbc63ee8d63d90663c77` |
| `gps_pure.h` | `e96b044245dc2d97b94f187ce9d943725a9420bc8ef6220e72a062ea72a5591d` |
| `ch_can_bridge.h` | `58937a40caf2013dcb271901c32b4384f82abc91445b8c863f00ae5abd0e094a` |
| `s3xy_ble.h` | `ef76189ea29fb779c92acfe37ffb318008772ef880a3ed4f0dbef47ec5ad4b11` |

## 功能对照

下表的 A/B 均为 T2CAN 的通道名。标准 3/Y 的 Body+Chassis 布局中 A 对应逻辑 Vehicle/Body，B 对应 Chassis。其 Party+Chassis 布局的 A 对应 Party，缺少 Vehicle/Body。Y L 使用 Party+VH 布局。各行的 SANPO RX 为观测输入。新功能的车侧发送和 CAN4 输出均为零，基线 Config v4 路由仍独立工作。

| 功能与 T2CAN 入口 | 原输入、时序与车侧发送 | 原页面参数、状态 | SANPO 范围、验证与缺口 |
| --- | --- | --- | --- |
| Advanced EAP 自动转向灯，`can_runtime.h`、`vehicle_logic.h` | 标准 3/Y 的 Body+Chassis、Y L 的 Party+VH。行为码来自 Chassis `0x24A/8` 或相应 profile 的 Party 请求。依赖 NOA 新鲜度与稳定期、方向请求、取消暂停、驾驶员输入和发送载体。带拨杆路径涉及 `0x249/4`，另有按车型的拨杆替代路线。会生成或修改车侧帧。 | 启停、响应延迟、NOA 稳定期、取消暂停、发送模式、状态和计数。 | CAN1 只解码 `0x24A/8` 行为码。主动部分不可用。缺少在当前车型对 NOA、驾驶员优先、按键/拨杆变体以及与 C3 现有 CAN2 `0x249/4` 的仲裁、计数器和校验验证。 |
| 电池预热，`preheat_runtime.h`、`preheat_pure.h` | 标准 3/Y Vehicle/Body A，Y L VH B。原车 `0x082/8` 或 HW4 `0x347/8` 用于识别请求类型。依赖 `0x332/6` mux0 包温、`0x212` BMS、`0x241` 冷却液、`0x252` 功率、`0x2E1` 加热状态等。原实现会周期发送，基本间隔 100 ms，还使用启动等待、冲突及关停条件。 | 功能入口、会话启停、目标温度、BMS/热管理、请求年龄和 TX 统计。 | CAN2 只解码 `0x332/6` mux0 原车平均包温。预热不可用。现有档案能看到 `0x347` 等原帧，需要当前车型可核验的请求/响应、功率与停机信号、原车帧仲裁及独立复核证据。 |
| TLSSC Restore `0x331`，`vehicle_logic.h`、`web_api.h` | 标准 3/Y 的 Chassis B，当前参考另有 S/X profile 的 A 路径并要求 DLC8。标准分支 RX 检查标准数据帧和有效负载，随原帧改写并补发，依赖车型、独立 Restore 设置和 TX 门控。 | `bannedCar` 和 Restore 分开的设置。当前快照的 Restore 入口及 RX 函数未把 `bannedCar` 当作直接前置条件。 | CAN1 只观测 `0x331/6` 原车低六位，DLC6 来自档案。主动修改不可用。缺少当前车型的字节定义证据、目标 ECU 接受/共存实证和授权。 |
| TLSSC 控制与道路限制，`vehicle_logic.h` | `0x3FD/8` mux0 的控制帧，依赖 AP、NOA、道路上下文 `0x238` 等。会随原帧合成车侧输出。 | 指定 fork 的 TLSSC 面板含 Enabled、Block on Highways、Pause TLSSC During NOA 三项，另有道路上下文状态。 | 不可用。缺少按车型的道路/AP 有效性和控制帧冲突证据。FSD 位观测独立。 |
| FSD 可视化与环境模式，`fsdLabObserveStock` | 支持有 Chassis B 的非 S/X profile。`0x3FD/8` mux0 的可视化状态位，mux2 的环境模式；LAB、可选 AP 暂停、原帧新鲜度和共享发送路径决定回显。 | 可视化开关和值、环境值、AP 暂停、原值/年龄、成功和失败计数。 | CAN1 只解码 mux0 原位。主动回显和 mux2 编辑不可用。档案在两个端口都有此 ID，缺少车型级 AP 新鲜度、原车帧共存和实际显示效果验证。 |
| Service Mode，`httpServiceModeSend` | 依赖 LAB 模式、可达的 Vehicle/Body 总线及 TX 门控。标准布局 A、Y L VH B。发一次 `0x339/8` 请求。 | 可用状态、总线、进入与退出。 | 不可用。CAN2 历史有原车 `0x339/8`，缺少有权限的车辆状态、原帧冲突、接收端响应及退出验证。 |
| GPS 与道路上下文，`gps_pure.h`、`gpsStatsToJson` | CAN B 原车 `0x04F/8` 位置及 `0x2F8/8` 运动，GPS 页面本身只读。BLE 白名单还可带 `0x309`、`0x3D9` 原始记录。 | 位置、精度、速度、航向、年龄、NMEA/天线状态，另有 CH BLE 白名单。 | CAN1 解码 `0x2F8/8` 运动数据和有效性。`0x04F/8` 无样本，定位需要验证数据源或成对验证 `0x309/0x3D9` 定义。C3 定位消费未验证。 |
| CH CAN BLE、S3XY，`ch_can_bridge.h`、`s3xy_ble.h` | Chassis B 白名单经 BLE notify 发送；订阅和队列状态影响送达。S3XY 扫描、配对、握手、按键可调用转向灯/取消动作。 | BLE 主开关、设备名称、白名单、扫描/配对/动作、自动连接与收发统计。 | 不可用。当前 STM32 网关无 BLE 硬件接口或协议栈证据。完成需要独立 BLE 硬件、明确的 C3 接收端及端到端协议验证。 |
| ULC、Auto Lane Change、Vision | `0x3F8`、`0x293` 或 S/X `0x218`、`0x3FD/8` mux1，按 profile 选 Party/Vehicle/Chassis。依赖 AP、原始模板和 freshness，主动修改。 | 启停、目标总线、模式、时序、统计。 | 不可用。需要车型和可操作状态、车侧共存、计数器、授权及 C3 路径证据。 |
| R79 / Country / Summon / Continuous AP | 标准车型 Chassis 或 Y L VH 的 `0x3FD/8`、`0x3F8`，Country 还涉及 `0x238`、`0x7FF`。S/X 部分用独立帧。AP 状态、原车模板、窗口和每车型路由共同约束主动输出。 | R79 模式、地区、Summon、AP 开关及状态。 | 不可用。缺少车型匹配、当前原车状态、共享发送路径与车辆端授权证据。 |
| NAG/DMS、ISA、右滚轮、车窗 | 按车型和拓扑使用 `0x399` 或 Legacy `0x39B`、`0x3FD` mux1、滚轮模板或 `0x3C2`；依赖 AP、人工输入优先、状态/周期，主动修改或生成。 | 抑制模式、滚轮周期、DMS/ISA 设置、车窗 LAB 请求及计数。 | 不可用。需要明确的驾驶员监控/原车输入语义、相应授权和同 ID 冲突/原帧证据，其中 `0x3C2/8` 是现有 C3→Vehicle 规则。 |
| Pedal Map、AP Drive Profile | `0x334/8` Vehicle/Body，Y L VH 或标准 Body A，依赖原车帧和状态，主动改写。 | Pedal Map、AP 驾驶档位、回收级别和状态。 | 不可用。当前档案在两路均有该 ID，缺少各自布局定义、确切状态和驾驶控制共存证明。 |
| USB CAN、研究抓包、驾驶监控抓包、诊断 | 原 CAN 数据及 RX/TX/Bus-Off 事件，依赖缓存、过滤、触发条件。ESP32 的 passive USB 模式会冻结其主动功能。 | 开关、标签、过滤、触发、CSV、诊断和恢复。 | 原 Gateway Studio 扫描、诊断、遥测、黑匣子和 JSONL/ASC 保留。T2CAN 特有的研究标签、导出格式及驾驶监控实验未移植。 |
| Profile、Wi-Fi、恢复出厂、OTA | ESP32 NVS、Wi-Fi/WebServer、BLE 数据及 OTA 分区。 | 车型/拓扑、网络、重启、重置、升级。 | Studio 继续使用 Config v4 及已授权的 USB/HTTP 能力。保留原 SANPO USB OTA 和出厂区保护。 |

## CAN 与配置兼容

| SANPO 配置端口 | 用途与本次输入 | 效果 |
| --- | --- | --- |
| MCU2 CAN1 | Chassis。内部观测 `0x3FD/8` mux0、`0x331/6`、`0x2F8/8`。另读取已有路由的 `0x24A/8`。 | MCU2 选择性送 SPI，MCU1 解码并供 USB 查询。 |
| MCU2 CAN2 | Vehicle。读取已有路由的 `0x332/6` mux0。 | 继续承载既有反向规则。 |
| MCU1 CAN3 | Party。 | 原有引脚、指纹和路由。 |
| MCU1 CAN4 | C3。 | 保留所有原路由及 `remap_id`。Chassis `0x24A/8` 保留原 ID，Vehicle `0x24A/1` 为 `0x64A`。C3→Vehicle 的 `0x679/7`、`0x249/4`、`0x3C2/8` 保留。 |

观测的槽位、长度、标志与复用信号由 `protocol/gw_t2can.c` 校验，缓存位于 MCU1 RAM。要求端口按模板固定并识别、MCU2 配置同步、车侧无 Bus-Off。晚到、错误 DLC、错误端口及扩展/远程/TX 帧不进入观测。超 2 秒的数据过期，标记反映快照读取时刻。该期限仅影响显示。内部输入加入 MCU2 的 SPI 白名单旁路，正向 Router 仍只用 Config v4。三条内部专用 ID 无 CAN4 规则。两条本来有 CAN4 路由的输入仍按原配置转发。

配置没有升级步骤。Config v4、984 字节、CRC、保留位要求、A/B 地址、SPI 镜像和前 24 条遥测顺序均沿用。v1.2.1 发布基线：当时的 HW4 模板 rev 3 保留 `reverse_tx_enabled=true`，镜像 CRC `0x4B78CBF9`，SHA-256 `96a47dacd97e26dba8cf2b8ef2e80f50ec998b5e2cccd7af3ff593ae7592cac0`，与既有生成镜像逐字节相同。当前 `host/hw4_modely_2024_config.json` 模板为 rev 4：镜像 CRC `0x97675ED4`，SHA-256 `8273ce2049aa2dffcc99c87fcea65fe19090232566c8cccb8887f1ef4caa6207`，41 条正向、44 条规则，在原 38 条正向规则后追加 Chassis（`LOGICAL_BUS_1`）专用的 `0x5D9`、`0x389`、`0x5E9`（DLC 8）只读规则。A/B 仿真覆盖写入中断、回读失败及重启选槽。回退到 Phase 3 v1.2.0 时保留原有 A/B 页，任何配置字节都无需转换。v1.2.0 镜像可用原有身份、状态和配置协议，T2CAN 页会显示旧固件无此接口；旧 MCU2 与 v1.2.1 MCU1 混用时，旧从机继续按旧过滤表，额外内部观测无法保证到达。

## 页面与接口

打开 `host/sanpo_gw_studio.html`。Web Serial 或 WebUSB 连接 MCU1，进入「T2CAN」，点击「读取状态」。也可运行 `python3 gateway/host/sanpo_gw_studio.py`，浏览器访问本机 `http://127.0.0.1:8765`。桥接沿用原监听范围和访问检查。`GET /api/t2can` 使用 USB `GET_T2CAN (0x08)` 的版本 1 回包，CLI 子命令为 `t2can`。没有 T2CAN 写接口。原配置用「规则配置」写入并逐字节回读。未连接、线路未就绪、MCU2、旧固件和错误回包各有可见状态。

## 三个原问题

| 触发与改动 | 主机证据 |
| --- | --- |
| MCU1 已同步时，DMA 启动失败或完成等待超时。该路径未进 CRC 错误处理，保留了对端可用性。现在立即增加错误计数、清对端同步状态、取消待发反向批次，保留收包序列以避免恢复时误收重复批次。MCU1 在排队发送前处理已知传输结果。 | 从旧 MCU1 循环提取同一调度片段，注入启动失败、超时，两路均得 `peer=1 cfg_synced=1 mode=3`；替换为修补后的循环后均得 `peer=0 cfg_synced=0 mode=2`。双 MCU 模拟还验证有效回包和配置重新同步。物理 MCU2 断链仍使用既有 250 ms peer 超时。 |
| 已识别后收到来自错误端口的排他指纹且无 Bus-Off。以前忽略整段帧。现在立即撤销旧映射、增加 epoch 并用现有 2 秒窗口重新识别。错误/不完整窗口维持关闭，完整干净窗口恢复。 | 基线两条断言失败（映射仍有效）。修补后通过静默、TX 标签误命中拒绝、通电错线、`MISMATCH` 静默保持及接回正确线路重识别。静默本身不能区分休眠和拔线，首次矛盾指纹到达前无法证明热拔插已被识别。 |
| USB IN 暂停且发送缓冲已满时到达查询或 OTA。旧 `send_blocking` 循环可跑过约 200 ms 后丢回复。现在在执行命令前预留一帧空间，OUT 队列吃紧时暂停 rearm，让 USB NAK。OTA 用同一 CDC 会话的 IN 完成计数，USB reset 后不能误把落空 ACK 当已送达。 | 编译原管理调度函数 + USB 桩，满缓冲条件的非阻塞/无丢失断言在基线失败。修补后查询保留序号且只执行一次，文本与二进制 OTA 等 ACK 再计时 100 ms。已连接但无 IN 完成时不会超时进入 DFU；重枚举适用原 1.5 s 断连回退。真实 USB 包时序待台架。 |

## 验证范围

- Native C 用 ASan/UBSan 测 Config v4、路由/remap、双向许可和限速、旧镜像、模拟 Flash A/B、SPI 双 MCU、五种观测及其拒绝条件。v1.2.1 发布基线用当时的 rev 3 模板镜像验证 41 条规则、38 条正向、3 条反向、5 条 remap、24 指纹，车侧 TX mask 为 `0x04`。当前 rev 4 模板镜像为 44 条规则、41 条正向、3 条反向、5 条 remap、24 指纹，TX mask 仍为 `0x04`；另断言 `0x5D9`、`0x389`、`0x5E9` 只在 Chassis DLC 8 时原样转发到 C3，错误 DLC、Vehicle/Party 来源及 C3 反向均拒绝。
- Node 测试对比 JS/Python 编解码并模拟共用同一 FrameLink 的 Web Serial/WebUSB 请求。覆盖新页正常/未就绪/无连接/旧固件/MCU2/错误回包、提交失败与回读不一致。HTTP 测试通过本机随机 loopback 端口与 PTY 运行，覆盖新旧页面接口、配置失败、抓包、遥测、黑匣子及访问范围。
- `verify_gw_elf.py` 保留禁止主动旧逻辑和 HAL TX API 检查。对曾被禁止的 `0x331`，只允许被动观察协议头的一条精确声明，并检查观察解码和状态编码只链接在 MCU1，过滤判定链接到两颗 MCU。
- 历史 61,059 帧的 Phase 1 本地抓包中，模板指纹按归档端口分组呈现互斥。档案 CAN1 有 150 条 `0x24A/8`、15 条 `0x331/6`、15 条 `0x2F8/8`，且档案 CAN1/CAN2 均有 30 条 `0x3FD/8` mux0。档案 CAN2 有 7 条 `0x332/6` mux0。Phase 1 角色和端口编号属于该次归档，当前 Phase 3 的设备接线、C3 实际接收、Panda 策略、车型和固件仍未知。
- 本次未做硬件台架、持续吞吐、USB 真实 NAK/IN 完成、物理线路换接、C3 端到端或实车验证。源码未部署，也没有操作设备或网络设置。

## 首次 v1.2.1 构建记录

本节为 v1.2.1 发布基线的历史记录，使用当时的 rev 3 模板（CRC `0x4B78CBF9`）；当前 rev 4 模板的结果见上文。

`arm-none-eabi-gcc 15.2.1` 交叉编译及 ELF 检查通过。38 项 Gateway 主机测试通过。Native C 主套件 11,187 项断言通过，HW4 旧镜像回归 78 项通过，用基线 C 二进制读取同一镜像的 11 项断言也通过。旧 V83 的独立 USB OTA CLI 测试另有 2 项通过。V83 的独立 CustomerApp 模拟器需要当前 Python 未安装的 Unicorn。

产物与 ELF/BIN 完整哈希位于 `gateway/build/t2can-integration` 的 `SHA256SUMS.txt`。Flash 上限 106,496 B，RAM 上限 147,456 B。RAM 按 ELF 已分配区域末端计算。

| BIN 路径（相对产物目录） | Flash | RAM | BIN SHA-256 |
| --- | ---: | ---: | --- |
| `mcu1_gateway/mcu1_gateway.bin` | 38,044 B（+1,028） | 66,944 B（+72） | `d5c1b8b7848d3bd8921d082f34087f50229b7e5815df8cbe8591d1c1ab4c7186` |
| `mcu2_collector/mcu2_collector.bin` | 31,884 B（+340） | 51,208 B（+8） | `729661fbd529a671c91a3f44b05423755ac3f8dd40ac67e46d1153d9d52ea05b` |

## Astra 复审与 v1.2.2 台架候选

Astra 审核发现 MCU2 旧发送循环可能在撤销授权后继续提交软件积压帧，且从机 SPI 的 DMA 错误和 CRC 错误可保留旧授权。第二次审核找到了同代次下两个合法 SPI 包迅速撤销和恢复授权的情况。修补在更新模式、哈希、映射代次或端口映射时锁存撤销。MCU2 在计算本轮授权前消化 SPI 输入，并先清软件队列、请求取消 FDCAN 硬件待发帧。DMA 异常未恢复时关闸，CRC/接收错误撤销缓存授权。故障注入覆盖授权撤销、代次变化、DMA、CRC 和快速恢复。Astra 最终复审未发现新的交付阻断项。

USB 按原 CDC 会话读每个字节并提交回复，在重枚举期间阻止命令跨会话拼接。主机故障注入覆盖命令中途重枚举和新会话继续查询，以及前版已有的文本、二进制 OTA ACK 和断连回退。

最终候选通过 39 项 Gateway 主机测试、2 项旧 USB OTA CLI 测试、交叉编译及 ELF 检查。随附 BIN 与 ELF 的完整哈希在 `gateway/build/firmware-v1.2.2/SHA256SUMS.txt`。

| BIN | Flash | 已分配 RAM | SHA-256 |
| --- | ---: | ---: | --- |
| `mcu1_gateway.bin` | 38,092 B | 66,944 B | `df4eb7740d700d5d29d04e590ba2dc240f171f8d1da8fc8d42273ae401851adc` |
| `mcu2_collector.bin` | 31,956 B | 51,200 B | `da02f532b209708d648ce2431b4ab7d75adf5fba0d56620cc4f06ecbc625a05b` |

FDCAN 中止是向控制器提交取消请求。物理故障中断可能落在 FIFO 提交期间。取消完成时间、总线上最后一帧以及满负载下的 SPI 延迟仍需台架测量。本次未刷机或连接设备。

## v1.2.4 热管理监测与台架控制

本版以 [onemiless/t2can-universal-unlock 的固定提交](https://github.com/onemiless/t2can-universal-unlock/tree/76fbaee0731edaadb501c7729ea3007a784a3a5b) 为移植基准（main，v3.30.3）。Studio 的「T2CAN」页提供两组独立操作。

- 「监测热管理数据」使 MCU1 通过 SPI 选择 MCU2 CAN2 观测，显示 BMS 预热许可、加热状态、驻车加热功率上限、冷却液流量、前后电机加热功率。开关初始关闭，存于 MCU1 RAM。USB 命令 `T2CAN_THERMAL` 空载荷读取状态，一字节 0 或 1 设置监测。采样要求原 HW4 映射、镜像同步、车侧无 Bus-Off；样本 2 秒过期。网页支持手动及 250、500、1000 ms 刷新。基本快照沿用 43 字节版本 1。
- 「MCU1 台架模拟」用 Web 输入驱动 MCU1 RAM 中的虚拟输出。模拟转向灯按两路方向输入处理同一会话：C3 同向接管只更新来源；异向接管改变方向；取消持续到两路均空闲。此仲裁仅适用于明确输入同一会话的模拟面板。模拟预热需要有效包温与 BMS 许可，达到目标或许可撤销即停，重新启动需要新的开启请求。模拟 FSD 可视化可设置 AP 激活期间暂停，模拟维修模式可切换进入与退出。所有模拟状态复位后清除。
- Web Serial、WebUSB 和 Python 桥接共用 MCU1 回包。台架命令没有 CAN 发送调用，也不订阅实际 C3 请求。设备已有 Config v4、转发规则及逆向放行条件独立生效。升级需要两颗 MCU 均使用 v1.2.4 才能取得新增 SPI 观测。GPS 和变道意图没有单独页面。

### 原版 TLSSC 需求（v1.2.4 基线）

以同一固定提交的标准 HW4 Model Y 为目标。原版 v3.30.3 更新记录中另列的 Model YL 属于不同车型配置。

| 原版 Web 选项 | 要确认的设备行为 |
| --- | --- |
| TLSSC Enabled | AP 条件满足时能区分开关设定与设备报告的 TLSSC 工作状态。 |
| Block on Highways | 道路被确认为受控通行道路时可确认暂停，并显示道路判定是否有效。 |
| Pause TLSSC During NOA | 可区分 Autosteer 和 NOA，在两者切换时确认暂停条件。 |
| TLSSC Restore | 独立于进入或退出 Service Mode；需要目标设备对恢复结果的反馈。 |

v1.2.4 的 CAN1 原车配置字段属于观测数据。v1.2.5 软件台架的请求和接收端回执见下节。

## v1.2.5 软件仿真器接口（历史版本）

Studio 的「软件仿真台架」面板分别显示 Web 请求、MCU1 计算的输出目标和接收进程最后报告的实际状态。MCU1 使用 USB 管理命令 `T2CAN_HIL`（0x0B），不占用四个车辆 CAN 端口。设备复位后设置全关、目标包温 40 °C。v1.2.4 的内部虚拟动作面板已由此接口取代。原有 CAN 观测、热管理监测和 Config v4 路由独立运行。

| 输出键 | 仿真器收到的目标 |
| --- | --- |
| `preheat` | BMS 已许可且包温已知并低于目标时开启；达到目标、运行中丢失许可或温度就停止，恢复后需要重新请求 |
| `visualization` | 请求开启且已知 AP 未激活时开启；AP 激活或状态未知时暂停 |
| `service` | 仿真维修模式请求 |
| `tlssc` | AP 已激活，且所选高速、NOA 暂停条件均明确未触发时开启 |
| `block_highways`、`pause_noa` | 两个独立策略开关，参与 MCU1 的 TLSSC 输出计算 |
| `restore` | 单独的仿真 Restore 请求，与 `service` 独立 |

在连接 MCU1 的主机上运行随固件提供的 Studio 桥接（`python3 sanpo_gw_studio.py --port 8766`）。接收端可导入同目录的 `sanpo_gw_hil.SimulatorLink`，也可用 `python3 sanpo_gw_hil.py --studio-url http://127.0.0.1:8766` 进行逐行 JSON 交换。每行输入一次采样，每行输出一次完整目标。仿真器需实现以下接收循环，原有仅消费 CAN 的程序需接入此接口。

1. 首次输入包含 `generation: 0`、`observed: {}`、`facts` 和 `temperature_c`。事实键为 `bms_permitted`、`ap_active`、`controlled_highway`、`noa_active`。未知事实省略或填 null，温度可为 −40 至 80 的整数或 null。
2. 响应含 `generation`、`outputs`、`target_c` 和 `lease_ms`。将各输出作为仿真设备的**目标状态**，仅在状态改变时触发对应动作。
3. 下一次交换带上已处理的版本号和仿真器**自行读取**的 `observed`。例如维修模式接受失败时回报 `{"service":false}`，没有测量来源时省略。不要用 `outputs` 填充 `observed`。Web 允许同时显示目标“开”和回报“关”。
4. 同一进程串行交换，建议周期 250–500 ms。仿真器必须在距最近一次有效响应满 2000 ms 时自行撤销输出。MCU1 在下次处理请求时检查超时，撤销请求并清除回执。过期版本的回执不会确认新的设置。复位或断线重连后适配器重新握手。

直接 HTTP 对接使用本机桥接的 `POST /api/t2can/simulator`，在上述输入中额外提供每轮运行唯一的非零 uint32 `session`。一个在线会话独占回报入口。网页的设置接口仅允许写单项请求或目标温度。

## v1.2.6 独立网关框架

接通板卡独立电源后，MCU1 在 USB 初始化之前从 Flash 加载路由及七项设置。用配套 Studio 连接 MCU1，在 T2CAN 页的「网关本地设置」逐项更改。Web 确认保存成功后可以拔掉 USB。版本 1.2.6 已移除模拟器回报和租约路径。

每次实际变更将当前路由镜像和设置写到非活动配置槽，并做读回校验。相同设置跳过擦写。新增的八字节扩展位于原记录之后，旧记录加载为全关、目标温度 40 °C。扩展先写并验证，原记录随后提交。路由镜像仍为 984 字节。旧固件可以读原路由；降级后通过旧固件重写路由配置，将不保留新增设置。

观察入口位于 `gateway/firmware/mcu1_gateway/gateway_hook.c`。正向在路由匹配后、CAN4 入队前调用。反向在匹配和限速通过后、本地 CAN3 或远端 SPI 发送队列入队前调用。目标口为最终物理端口，远端目标仍使用 CAN1 或 CAN2 编号。每次调用表示一次准备入队的尝试；队列满、后续超时或硬件发送失败仍可能发生。帧按指针传入（可原地改写 `data[0..7]`），钩子返回放行或丢弃；另提供额外帧发送接口。七项开关的改写实现见下节。

macOS 本机编译与校验：

```sh
cd /Users/mile/Documents/ChatGPT/SMT32
export PATH="/Applications/ArmGNUToolchain/15.2.rel1/arm-none-eabi/bin:$PATH"
python3 gateway/tools/build_gw.py && python3 gateway/tools/verify_gw_elf.py
```

原始产物在 `gateway/build/mcu1_gateway/mcu1_gateway.bin` 和 `gateway/build/mcu2_collector/mcu2_collector.bin`。

## 七项开关的车侧改写接入

上节的空观察函数已替换为可改写的钩子，并按 T2CAN v3.30.2（`onemiless/t2can-universal-unlock` 固定提交）移植七项开关的车侧报文改写。参考目录仍为 `/Users/mile/kimi/esp32`。

### 接口

`gateway_hook.c` 的入口改为指针并返回裁决：`int GwGateway_Observe(gw_can_frame_t *frame, uint8_t destination_port, const gw_gateway_ctx_t *ctx)`，返回 `GW_HOOK_PASS` 或 `GW_HOOK_DROP`；`GwGateway_Tick(ctx)` 负责输入老化、周期预热发送和 Service Mode 边沿。`gw_gateway_ctx_t` 携带设置、`port_of_bus`、`now_ms` 和 `gw_gateway_tx_t` 额外帧接口。`main.c` 的正向与反向调用点都把 `&out` 传进去，反向路径同时补上 `now_ms` 参数。

钩子只写 `data[0..7]`。`port`、`id`、`dlc`、`flags`、`ts_us` 一律不动：反向侧 MCU2 的 `GwRouter_VerifyCarTx` 依据镜像 Config v4 复核端口/ID/DLC/时标/模式，正向侧 CAN4 队列固定走 CAN4，改这些字段只会被拒绝或让路由统计失真。

`main.c` 提供的 `hook_emit` 只把帧压入 `s_rev_spi_ring` 或 `s_can3_tx_ring`，入队前仍要过 `GwTxGate_Allowed`。因此额外帧与 C3 反向帧走同一条授权链，没有旁路。额外帧不计入 `s_router.rev_forwarded`（该计数含义是「C3 帧被接受」，注入帧不是 C3 帧）。

### 开关到报文的映射

| 位 | 开关 | 报文与字节 | 触发方式 |
| --- | --- | --- | --- |
| 0 | 电池预热 | 周期 100 ms 发送固定载荷：HW4 `0x347` 为 `AF 24 9D 1D FF 03 F2 07`，标准 3/Y `0x082` 为 `AB 50 C8 13 FF 03 8E 14` | 钩子注入，`enabled_mask` 位 0 + 15 s 启动延时；包温达 `target_c` 自动停 |
| 1 | FSD 可视化 | `0x3FD` mux0 `data[5]` 位 6 置 1；mux2 `data[7]` 位 4..6 置 1（Normal） | 原地改写，仅 Chassis 目标口 |
| 2 | Service Mode | `0x339/8`，`data[5]` = `0x80` 进入 / `0x00` 退出，其余字节 0 | 钩子注入，位 2 边沿触发一次 |
| 3 | TLSSC Enabled | `0x3FD` mux0 `data[4]` 位 6/7（载荷位 38/39）置 1 | 原地改写，需 AP 激活 |
| 4 | 高速暂停 | 同上，`0x238` 的道路上下文（位 28 gpsRoadMatch、位 37 controlledAccess，两帧滞后确认）成立时释放位 38/39 | 原地改写，2 s 无帧即失效打开 |
| 5 | NOA 期间暂停 | 同上，`0x399` 状态 5（NOA）时释放位 38/39 | 原地改写 |
| 6 | TLSSC Restore | DAS 配置帧 `data[0]` 保留高 2 位、低 6 位强制 `0x1B`，其余字节原样 | 原地改写 |

TLSSC 位只释放本机置起的位：被车自己置起而本机未改写的帧不会被清。代码里对该 ID 不写字面量，沿用 `gw_t2can.h` 已白名单的 `GW_T2CAN_DAS_CONFIG_ID`，`verify_gw_elf.py` 未改动。

### Counter 与 Checksum

七项功能涉及的报文都不带滚动计数或校验和，因此不需要重算：参考实现直接复制帧后只改固定位，预热/Service 使用常量载荷；`preheat_pure.h` 亦明示该帧无计数器与校验和。本机抓包 `SANPO_VEHICLE_CAPTURES/20261126-185329-hw4-modely` 佐证：`0x3FD` 三个 mux 各 30 帧逐字节相同，`0x331/6` 15 帧逐字节相同。所以改写保证未点名字节原样保留，不引入任何重算。带计数/校验的 `0x238`、`0x332` 等只做输入解码，不写。

### 台架配置模板

默认模板 `host/hw4_modely_2024_config.json` 与它的 41 正向 / 3 反向断言完全不动。七项功能的车侧出口需要授权规则，放在可选模板 `host/hw4_modely_2024_config_rev5_bench.json`（revision 5）：在原 41 条正向之后追加 5 条反向规则——Chassis 的 `0x3FD/8`、`0x331/6`，Vehicle 的 `0x339/8`、`0x347/8`、`0x082/8`。合计 49 条规则（41 正向 + 8 反向），24 指纹，镜像 CRC `0x08998D2A`。校验与编码通过 `gw_proto.validate_config` / `encode_config`。

刷 rev5 后 `GwRouter_CarTxNeededMask` 由 `0x04` 变为 `0x06`（CAN1 Chassis 与 CAN2 Vehicle 都会离开监听进入正常模式），MCU2 必须同步同一镜像才开始 `BIDIR_ACTIVE` 反向发送。这是比 rev4 更大的车侧发送面，只应在离线台架使用。

### 已知偏差与限制

- 预热帧默认按 HW4 `0x347` 发送（模板与抓包均为 HW4 Model Y）；若钩子看到车辆自己的 `0x082`，按参考规则切到 `0x082`。
- 高速暂停依赖 `0x238` 的 `gpsRoadMatch`。本机无 GPS 输入，该位来自车辆帧本身；若车辆不置该位，高速暂停不会生效，与参考一致。
- 7 项功能都没有 AP/挡位/车速联锁（除 TLSSC 需 AP 外），与参考一致。
- 本机只做了交叉编译、ELF 校验和主机侧单测；未刷机、未接车、未做 CAN 台架，实际报文接受度与总线时序仍需硬件验证。
- `verify_gw_elf.py` 统计：MCU1 flash 40,372 B / RAM 67,080 B，MCU2 flash 32,156 B / RAM 51,200 B；native 11,274 断言、Gateway 主机测试 41 项通过。

# Tesla Bus 1 动态 TX 白名单使用指南

## 适用范围与前提

用于放行 Tesla **Bus 1（Vehicle Bus）** 上的非核心车身/交互类扩展 CAN 报文（如灯光、舒适控制、外设交互等），使后续增删改扩展报文**只需修改 Python 配置，无需再次编译和刷写 Panda 固件**。

- **硬件兼容**：C3（STM32F4/DOS）、C3XL（内部 SPI）、C4（STM32H7 内部 SPI）及外接 USB Panda。
- **首次前提**：需将包含 `0xe9` / `0xea` 控制指令的新版 Panda 固件刷入一次；之后仅改 Python 代码即可。
- **未刷旧固件兼容**：当白名单为空（默认）或非 Tesla 车型时，`pandad` 不会发送 `0xe9`/`0xea`，与旧版 USB/SPI Panda 固件完全兼容。

---

## 如何新增或修改 Bus 1 报文（无需重刷 Panda）

### 1. 在 Python 中声明白名单规则

编辑 `opendbc_repo/opendbc/sunnypilot/car/tesla/values.py` 中的 `TESLA_DYNAMIC_TX_WHITELIST`：

```python
TESLA_DYNAMIC_TX_WHITELIST: tuple[tuple[int, int, int, bool, int], ...] = (
  # (bus, addr, len, require_engaged, min_interval_ms)
  (1, 0x3F5, 8, False, 50),   # 示例：Bus 1, 0x3F5, 8 字节, 未接管也可发, 最快 20 Hz
  (1, 0x2A0, 4, True, 100),   # 示例：Bus 1, 0x2A0, 4 字节, 仅接管时可发, 最快 10 Hz
)
```

各字段含义与合法范围：

| 字段 | 类型 | 合法范围 | 说明 |
|---|---|---|---|
| `bus` | `int` | **必须为 `1`** | 仅允许 Tesla Vehicle Bus（Bus 1），Bus 0/2 物理隔离 |
| `addr` | `int` | `0x001` – `0x7FF` | 标准 11-bit CAN ID，不能与静态保护 ID 重复，表内不可重复 |
| `len` | `int` | `1` – `8` | 发送帧的 DLC 必须与该长度完全一致 |
| `require_engaged` | `bool` | `False` / `True` | `True` 表示仅在 `controls_allowed`（接管状态）时放行，与 `0x249` 一致 |
| `min_interval_ms` | `int` | `0` – `4095` | 固件侧最小发送间隔（ms）；小于 `10` 时固件强制按 **10 ms（≤100 Hz）** 保底 |

### 2. 在业务层发送对应 CAN 帧

在车端发送逻辑（如 `TeslaCardAdapter` 或对应控制模块）构造 `CanData(addr, dat, 1)` 发送即可，确保：
- 总线号为 `1`，使用标准 11-bit 帧（扩展帧会被固件拒绝）；
- `len(dat)` 与白名单声明的 `len` 一致；
- 发送周期不快于 `max(min_interval_ms, 10)` ms（被拒绝的帧不会消耗限频窗口）。

### 3. 生效方式

- 无需重新编译或刷写 Panda 固件；
- 下一次进入 onroad 时，`card` 会将 `TESLA_DYNAMIC_TX_WHITELIST` 写入 `CarParamsSP.dynamicTxRules`，`pandad` 在切换进入 `SAFETY_TESLA` 之前自动完成清空与下发。

---

## 固件硬约束与安全边界（不可绕过）

以下约束在 Panda / `opendbc/safety` 固件层强制执行，Python 层无法绕过：

1. **核心安全隔离**：仅允许 Bus 1，Bus 0（转向 `0x488`、纵向 `0x2b9`、EAC `0x27D` 等）与 Bus 2 无法通过动态白名单发送任何帧。
2. **静态保护 ID 互斥**：Bus 1 上已有专属校验或 RX 监测的 ID 一律禁止注册（返回 `PROTECTED`）：
   - `0x3C2`（滚轮按键）、`0x249`（转向拨杆）、`0x679`（盲区氛围灯）、`0x300` / `0x301`（ARS408 雷达）、`0x3DF`（Vehicle Bus 检测）。
   - 这些报文继续走 `tesla.h` 原有静态校验逻辑。
3. **容量与频率上限**：最多注册 **16 条**规则；固件侧用 32 位微秒计时器强制最小间隔 ≥ 10 ms（≤100 Hz）。
4. **运行态门控**：
   - 要求检测到 Vehicle Bus（`HAS_VEHICLE_BUS`）；
   - `relay_malfunction` 触发时一律阻断；
   - `tesla_summon` 为真期间（Autopark / Summon 激活中，以及刚进入 `SAFETY_TESLA` 尚未收到首个 `DI_state` 之前）一律阻断；
   - 动态规则不参与 `check_relay` 和原车报文转发阻断（`fwd_hook`）。
5. **写入锁定与自动清空**：
   - 仅允许在非车端安全模式（如 `SILENT` / `NO_OUTPUT` / `ELM327`）下清空与写入；进入 `SAFETY_TESLA` 后立即锁定；
   - 离开 `SAFETY_TESLA`（切换到任意其他安全模式）或心跳超时时，固件自动清空动态表；
   - `pandad` 批量下发中若有任一条失败，会主动调用 `0xe9` 清空整张表，避免锁定半截规则。

---

## 线协议与日志排查

### 控制指令（SPI / USB 通用）

- `0xe9`：清空动态表，返回 1 字节状态码；
- `0xea`：追加一条规则，返回 1 字节状态码：
  - `param1`：`addr (bits 0..10) | bus (bits 11..12) | require_engaged (bit 13)`，`bits 14..15` 必须为 `0`
  - `param2`：`len (bits 0..3) | min_interval_ms (bits 4..15)`

### 状态码

| 值 | 含义 | 常见原因 |
|---|---|---|
| `0` | `OK` | 成功 |
| `1` | `LOCKED` | Panda 已处于车端安全模式，禁止修改 |
| `2` | `PROTECTED` | 命中 Bus 1 静态保护 ID（`0x3C2`/`0x249`/`0x679`/`0x300`/`0x301`/`0x3DF`） |
| `3` | `FULL` | 规则数超过 16 条上限 |
| `4` | `INVALID` | `bus != 1`、地址为 `0`、长度不在 `1..8`、保留位非零或重复 `(bus, addr)` |

### 排查方式

在 `pandad` 日志中搜索 `Panda dynamic TX whitelist`：
- `Panda dynamic TX whitelist added 0x...`：规则已下发生效；
- `... rejected with status N`：按上表状态码定位配置问题；
- `... got no status (legacy firmware?)`：当前 Panda 还是旧固件，需要先刷一次新版 Panda 固件。

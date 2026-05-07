# 设备上报与命令回复消息规范（对接版）

本文档基于当前代码实现整理，给服务端对接使用。

## 1. MQTT Topic 与编码

- 设备订阅控制：`device/{device_id}/control`
- 设备上报数据：`device/{device_id}/data`

编码说明：
- **业务上报消息（telemetry）**：使用 **CBOR** 编码后发送（不是 JSON 文本）
- **命令回复消息（ack/err）**：使用 **JSON 字符串**发送

---

## 2. 业务上报（Telemetry）统一外层结构

```json
{
  "t": "消息类型",
  "d": { "业务数据对象": "..." },
  "ts": 1710000000,
  "loc_once": 0
}
```

字段说明：
- `t`：消息类型（必填）
- `d`：消息体对象（必填）
- `ts`：Unix 时间戳（秒，必填）
- `loc_once`：仅定位单次上报会带（可选）

---

## 3. 设备上报消息类型与字段

## 3.1 心跳上报（`t=hb`）

`d` 字段：
- `device_id`：设备标识（IMEI/SN）
- `battery`：电量百分比（可能为 `null`）
- `mode`：当前模式（如 `normal` / `power_saving` / `find_car` / `Registration Model`）
- `vehicle_state`：非注册模式时带车辆状态（如 `driving` / `stopped` / `parked`）
- `location`：非注册模式时通常带定位对象（可能为 `loc` 或 `cell` 结构）；当 `vehicle_state=parked` 时不带

说明：进入 `parked` 时仍会触发一次 `loc_once` 定位上报（`t=loc`），但后续 `t=hb` 心跳不再包含 `d.location`。

示例：
```json
{
  "t": "hb",
  "d": {
    "device_id": "866123456789012",
    "battery": 78,
    "mode": "normal",
    "location": {
      "type": "loc",
      "data": [31.230416, 121.473701, 0.0, 8, 27.5, 1.2]
    }
  },
  "ts": 1710000000
}
```

## 3.2 充电状态变更（`t=chg`）

`d` 字段：
- `device_id`
- `charging`：`1` 充电中，`0` 未充电
- `battery`：电量百分比（仅 `charging=0` 的充电结束合并上报时携带）
- `mv`：电压（仅 `charging=0` 的充电结束合并上报时携带）

示例：
```json
{
  "t": "chg",
  "d": {
    "device_id": "866123456789012",
    "charging": 0,
    "battery": 76,
    "mv": 3920
  },
  "ts": 1710000060
}
```

## 3.3 电池状态（`t=bat`）

`d` 字段：
- `device_id`
- `battery`：电量百分比
- `mv`：电压（毫伏）

示例：
```json
{
  "t": "bat",
  "d": {
    "device_id": "866123456789012",
    "battery": 76,
    "mv": 3920
  },
  "ts": 1710000120
}
```

说明：充电结束场景已改为合并到 `t=chg` 一条报文中，`t=bat` 不再作为“充电结束后的第二条必发报文”。

## 3.4 定位上报（`t=loc`）

`d` 字段（GNSS）：
- `lat`：纬度（6 位小数）
- `lng`：经度（6 位小数）
- `speed`：速度字符串，2 位小数（如 `"0.00"`）
- `sat_used`：参与定位卫星数（可能有）
- `snr_avg`：平均信噪比字符串（可能有）
- `hdop`：HDOP 字符串（可能有）
- `acc`：旧格式兼容字段（可能有）
- `raw`：异常时可能直接给原始数据
- `find_car`：寻车模式定位会附带 `1`

外层可能增加：
- `loc_once`：`1` 表示单次定位命令触发，`0` 表示普通/寻车定位

示例（普通 GNSS）：
```json
{
  "t": "loc",
  "d": {
    "lat": 31.230416,
    "lng": 121.473701,
    "speed": "0.00",
    "sat_used": 9,
    "snr_avg": "28.60",
    "hdop": "1.10"
  },
  "ts": 1710000180,
  "loc_once": 0
}
```

示例（单次定位）：
```json
{
  "t": "loc",
  "d": {
    "lat": 31.230501,
    "lng": 121.473812,
    "speed": "3.20",
    "sat_used": 11,
    "snr_avg": "30.40",
    "hdop": "0.90"
  },
  "ts": 1710000200,
  "loc_once": 1
}
```

## 3.5 基站定位上报（`t=cell`）

`d` 字段：
- `cell`：基站列表（LBS 原始结构）
- `wifi`：WiFi 列表（如有）
- `find_car`：寻车模式时可能有

示例：
```json
{
  "t": "cell",
  "d": {
    "cell": [
      {
        "mcc": 460,
        "mnc": 0,
        "lac": 41011,
        "cellid": 17852301,
        "rssi": -83
      }
    ],
    "wifi": [
      {
        "mac": "AA:BB:CC:DD:EE:FF",
        "rssi": -67
      }
    ]
  },
  "ts": 1710000240
}
```

## 3.6 碰撞提示（`t=impact`）

`d` 字段：
- `device_id`
- `kind`：事件类型，默认 `impact_collision`
- `lin_mag_mps2`：线性加速度幅值（m/s²，2 位小数）
- `imu_state`：IMU 状态（如 `moving` / `stationary`）

示例：
```json
{
  "t": "impact",
  "d": {
    "device_id": "866123456789012",
    "kind": "impact_collision",
    "lin_mag_mps2": 53.28,
    "imu_state": "stationary"
  },
  "ts": 1710000300
}
```

## 3.7 版本上报（`t=ver`）

`d` 字段：
- `device_id`
- `version`：固件/应用版本
- `mode`：当前模式

示例：
```json
{
  "t": "ver",
  "d": {
    "device_id": "866123456789012",
    "version": "1.1.9",
    "mode": "normal"
  },
  "ts": 1710000360
}
```

## 3.8 OTA 状态上报（`t=ota`）

`d` 字段：
- `device_id`
- `version`：当前版本
- `status`：`busy` / `ok` / `error` / `skip`
- `desc`：状态描述文本

示例：
```json
{
  "t": "ota",
  "d": {
    "device_id": "866123456789012",
    "version": "1.1.9",
    "status": "ok",
    "desc": "Archive OK, reloading..."
  },
  "ts": 1710000420
}
```

## 3.9 周期日志上报（`t=cycle_log`）

`d` 字段：
- `device_id`
- `token`：来自命令请求的 token（用于对账）
- `totals`
  - `reboot_total`
  - `watchdog_trigger_total`
- `data`（各数组条数与成功数由云端对 `data` 内数组自行 `len` / 累加；**明细中不含 `module`/`source` 字段**）
  - `mode_switches`: `[{ts, mode}]`
  - `mqtt_connect_attempts`: `{connect_ok, connect_fail, tx_ok, tx_fail, tx_bytes_total, connect_fail_ts, tx_fail_ts}`
    - 连接尝试与发送按 `event+ok` 聚合计数，失败时间戳单独列表输出
  - `gnss_attempts`: `[{open_ts, method, success, ttff_s}]`
  - `charging_sessions`: `[{start_ts, end_ts}]`
  - `watchdog_triggers`: `[{ts, reason}]`
  - `device_reboots`: `[{ts, total_reboots}]`
  - `vehicle_events`: 轻量车辆事件数组，包含：
    - `kind=vehicle_state`：状态切换（`old_state/new_state/ts`）
    - `kind=minor_disturbance|harsh_dynamics|impact_collision`：轻微/剧烈/撞击（`lin_mag_mps2/ts`）

示例：
```json
{
  "t": "cycle_log",
  "d": {
    "device_id": "866123456789012",
    "token": "log-20260417-001",
    "totals": {
      "reboot_total": 3,
      "watchdog_trigger_total": 1
    },
    "data": {
      "mode_switches": [
        { "ts": 1710000000, "mode": "normal" },
        { "ts": 1710000600, "mode": "power_saving" }
      ],
      "mqtt_connect_attempts": {
        "connect_ok": 1,
        "connect_fail": 1,
        "tx_ok": 12,
        "tx_fail": 0,
        "tx_bytes_total": 1270,
        "connect_fail_ts": [1710000018],
        "tx_fail_ts": []
      },
      "gnss_attempts": [
        {
          "open_ts": 1710000100,
          "method": "periodic",
          "success": 1,
          "ttff_s": 15.0
        }
      ],
      "charging_sessions": [
        { "start_ts": 1710000200, "end_ts": 1710003800 }
      ],
      "watchdog_triggers": [
        { "ts": 1710000900, "reason": "mqtt_idle_timeout" }
      ],
      "device_reboots": [
        { "ts": 1710000000, "total_reboots": 3 }
      ],
      "vehicle_events": [
        {
          "kind": "vehicle_state",
          "old_state": "unknown",
          "new_state": "stopped",
          "ts": 1710000300
        },
        {
          "kind": "minor_disturbance",
          "lin_mag_mps2": 6.12,
          "ts": 1710000310
        },
        {
          "kind": "harsh_dynamics",
          "lin_mag_mps2": 13.88,
          "ts": 1710000316
        },
        {
          "kind": "impact_collision",
          "lin_mag_mps2": 28.41,
          "ts": 1710000320
        }
      ]
    }
  },
  "ts": 1710000480
}
```

## 3.10 设备事件上报（`t=evt`）

`d` 字段：
- `device_id`
- `event`：事件名（例如 `find_car_timeout_off`）
- `restored_mode`：仅寻车超时自动关闭场景可带，表示恢复到的模式
- `reason`：事件原因（如 `timeout` / `deadline_invalid`）

示例：
```json
{
  "t": "evt",
  "d": {
    "device_id": "866123456789012",
    "event": "find_car_timeout_off",
    "restored_mode": "power_saving",
    "reason": "timeout"
  },
  "ts": 1710000490
}
```

---

## 4. 命令回复（ACK/ERR）统一格式

注意：ACK/ERR 走同一上报 topic，但负载是 **JSON 文本**（非 CBOR）。

## 4.1 ACK 成功/失败回执

```json
{
  "type": "<请求type>",
  "cmd": "ack",
  "val": {
    "device_id": "866123456789012",
    "ok": 1,
    "ts": 1710000000,
    "req": {
      "type": "act",
      "cmd": "gnss"
    },
    "token": "server-token-001",
    "extra": {}
  }
}
```

字段说明：
- `type`：回显请求 type（`reg/mode/ota/act`）
- `cmd`：固定 `ack`
- `val.device_id`：设备号
- `val.ok`：`1` 成功，`0` 业务失败
- `val.ts`：回复时间戳
- `val.req`：原始请求的 `type/cmd`
- `val.token`：原请求 token（若有）
- `val.extra`：扩展信息（不同命令不同）

常见 `extra`：
- 重复 token：`{"dup":1}`
- 已注册：`{"already_registered":1}`
- 首次注册落盘：`{"persisted":1}`
- OTA 受理：`{"accepted":1}`
- GNSS 开关：`{"enabled":true}`
- 单次定位已启动：`{"started":1}`
- 周期日志回执：`{"reported":x,"pending_before":y,"pending_after":z,...}`
- 寻车延时成功：`{"extended_s":300,"expires_in_s":xxx}`
- 寻车关闭恢复前态：`{"restored_mode":"power_saving"}`

## 4.2 ERR 错误回执

```json
{
  "type": "err",
  "cmd": "bad_request",
  "val": {
    "reason": "missing_token",
    "detail": {
      "detail": "val must contain non-empty token, tk, or nonce"
    },
    "device_id": "866123456789012",
    "ts": 1710000000
  }
}
```

字段说明：
- `type`：固定 `err`
- `cmd`：固定 `bad_request`
- `val.reason`：错误码
- `val.detail`：详细信息对象（可空）
- `val.device_id`：设备号
- `val.ts`：错误时间戳

常见 `reason`：
- `payload_not_object`
- `missing_keys`
- `short_keys_not_allowed`
- `missing_token`
- `not_registered`
- `unknown_type`
- `unknown_mode_cmd`
- `find_car_not_active`
- `unknown_act_cmd`
- `bad_ota_val`
- `bad_gnss_val`
- `bad_buzzer_val`
- `bad_led_val`
- `loc_once_busy`

---

## 5. 对接注意事项（服务端必看）

- 设备上报通道存在两类编码：
  - telemetry：CBOR
  - ack/err：JSON 字符串
- 同一 topic（`device/{device_id}/data`）里可能混发上述两类数据，服务端需先做解码分流。
- `loc` 类型默认即时发送；`ver`/`ota`/`hb(含location)`等在弱网下可能入队后补发，可能存在时间延迟。
- 控制命令要求 `val` 内 token（`token/tk/nonce`）非空；重复 token 在 TTL 窗口内会直接 ACK（`extra.dup=1`），不重复执行。

---

## 6. 服务器字段类型定义表（建议 DTO）

说明：
- `Y` = 必填，`N` = 可选
- 类型写法：`string/int/float/bool/object/array/null`
- telemetry 为 CBOR 解码后的对象；ack/err 为 JSON 解析后的对象

### 6.1 Telemetry 通用外层

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `t` | string | Y | 消息类型：`hb/chg/bat/loc/cell/impact/ver/ota/cycle_log/evt` |
| `d` | object | Y | 业务数据对象 |
| `ts` | int | Y | Unix 秒时间戳 |
| `loc_once` | int | N | 仅定位消息可能出现，`0/1` |

### 6.2 `t=hb`（心跳）

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `d.device_id` | string | Y | 设备唯一标识 |
| `d.battery` | int/null | N | 电量百分比 |
| `d.mode` | string | Y | 设备当前模式 |
| `d.vehicle_state` | string | N | 非注册模式一般有值；注册模式不下发该字段 |
| `d.location` | object/null | N | 非注册模式一般有值；可为 `loc` 或 `cell` 风格；当 `d.vehicle_state=parked` 时该字段不下发 |

### 6.3 `t=chg`（充电状态）

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `d.device_id` | string | Y | 设备唯一标识 |
| `d.charging` | int | Y | `1` 充电中，`0` 未充电 |
| `d.battery` | int | N | 仅 `charging=0`（充电结束合并上报）时出现 |
| `d.mv` | int | N | 仅 `charging=0`（充电结束合并上报）时出现 |

### 6.4 `t=bat`（电池状态）

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `d.device_id` | string | Y | 设备唯一标识 |
| `d.battery` | int | Y | 电量百分比 |
| `d.mv` | int | Y | 电压，单位 mV |

### 6.5 `t=loc`（GNSS 定位）

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `d.lat` | float | N | 纬度（正常定位有） |
| `d.lng` | float | N | 经度（正常定位有） |
| `d.speed` | string/float/int | N | 常见为 2 位小数字符串 |
| `d.sat_used` | int | N | 使用卫星数 |
| `d.snr_avg` | string/float | N | 平均信噪比 |
| `d.hdop` | string/float | N | HDOP |
| `d.acc` | string/float/int | N | 旧格式兼容精度字段 |
| `d.raw` | object/array/string | N | 异常/透传原始数据 |
| `d.find_car` | int | N | 寻车模式附带，固定 `1` |
| `loc_once` | int | N | 单次定位命令触发时为 `1` |

### 6.6 `t=cell`（LBS 基站定位）

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `d.cell` | array | Y | 基站列表（内部字段按设备原始结构） |
| `d.wifi` | array | N | WiFi 列表 |
| `d.find_car` | int | N | 寻车模式附带，固定 `1` |

### 6.7 `t=impact`（碰撞提示）

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `d.device_id` | string | Y | 设备唯一标识 |
| `d.kind` | string | Y | 事件类型，通常 `impact_collision` |
| `d.lin_mag_mps2` | float | N | 线性加速度幅值 |
| `d.imu_state` | string | N | IMU 状态 |

### 6.8 `t=ver`（版本信息）

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `d.device_id` | string | Y | 设备唯一标识 |
| `d.version` | string | Y | 当前版本号 |
| `d.mode` | string | N | 当前模式 |

### 6.9 `t=ota`（OTA 状态）

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `d.device_id` | string | Y | 设备唯一标识 |
| `d.version` | string | Y | 当前版本号 |
| `d.status` | string | Y | `busy/ok/error/skip` |
| `d.desc` | string | N | 详细描述 |

### 6.10 `t=cycle_log`（周期日志）

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `d.device_id` | string | Y | 设备唯一标识 |
| `d.token` | string/null | N | 回显请求 token |
| `d.totals` | object | Y | 累计统计对象 |
| `d.totals.reboot_total` | int | Y | 累计重启次数 |
| `d.totals.watchdog_trigger_total` | int | Y | 累计看门狗触发次数 |
| `d.data` | object | Y | 明细数据对象 |
| `d.data.mode_switches` | array | Y | 元素 `{ts:int, mode:string}` |
| `d.data.mqtt_connect_attempts` | object | Y | 聚合计数+失败时刻 `{connect_ok:int,connect_fail:int,tx_ok:int,tx_fail:int,tx_bytes_total:int,connect_fail_ts:int[],tx_fail_ts:int[]}` |
| `d.data.gnss_attempts` | array | Y | 元素 `{open_ts,method,success,ttff_s}` |
| `d.data.charging_sessions` | array | Y | 元素 `{start_ts,end_ts}` |
| `d.data.watchdog_triggers` | array | Y | 元素 `{ts,reason}` |
| `d.data.device_reboots` | array | Y | 元素 `{ts,total_reboots}` |
| `d.data.vehicle_events` | array | Y | 轻量车辆事件：`vehicle_state` 含 `old_state/new_state/ts`；`minor_disturbance/harsh_dynamics/impact_collision` 含 `lin_mag_mps2/ts` |

### 6.11 `t=evt`（设备事件）

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `d.device_id` | string | Y | 设备唯一标识 |
| `d.event` | string | Y | 事件名称 |
| `d.restored_mode` | string | N | 恢复后的模式（寻车超时自动关闭时可带） |
| `d.reason` | string | N | 事件原因（如 `timeout/deadline_invalid`） |

### 6.12 ACK（命令成功/失败回执）

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `type` | string | Y | 回显请求类型：`reg/mode/ota/act` |
| `cmd` | string | Y | 固定 `ack` |
| `val.device_id` | string | Y | 设备唯一标识 |
| `val.ok` | int | Y | `1` 成功，`0` 业务失败 |
| `val.ts` | int | Y | 回复时间戳 |
| `val.req` | object | Y | 原请求摘要 |
| `val.req.type` | string | Y | 原请求 type |
| `val.req.cmd` | string | Y | 原请求 cmd |
| `val.token` | string | N | 回显请求 token |
| `val.extra` | object | N | 扩展结果 |

`val.extra` 常见字段（按命令）：
- `mode/find_car_delay`：`extended_s:int`、`expires_in_s:int`
- `mode/find_car_off`：`restored_mode:string`（恢复到进入寻车前的模式）

### 6.13 ERR（命令错误回执）

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `type` | string | Y | 固定 `err` |
| `cmd` | string | Y | 固定 `bad_request` |
| `val.reason` | string | Y | 错误码 |
| `val.detail` | object/null | N | 错误详情 |
| `val.device_id` | string | Y | 设备唯一标识 |
| `val.ts` | int | Y | 错误时间戳 |

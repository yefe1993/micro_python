# 周期日志（cycle_log）与服务器对接详细说明

本文档面向服务端研发与联调人员，基于当前设备端实现（`service/cycle_log_service.py`、`app/mqtt_client.py`）整理。

## 1. 对接目标与范围

- 云端通过控制命令触发设备上报周期日志（`report_cycle_logs`）。
- 设备将队列中的周期事件聚合后，以 `t=cycle_log` 的 telemetry 消息上报。
- 设备仅在 `publish_raw()` 返回成功后，清除已发送队列数据。
- 云端通过 ACK 的 `extra` 字段获取本次执行结果（reported/pending_before/pending_after/reason）。

## 2. MQTT 通道与编码

- **控制下发 Topic**：`device/{device_id}/control`
- **设备上报 Topic**：`device/{device_id}/data`

编码规则：
- `cycle_log` telemetry：**CBOR 二进制**
- 命令 ACK/ERR：**JSON 字符串**

服务端消费 `device/{device_id}/data` 时，必须先做“CBOR 与 JSON 双通道解码分流”。

## 3. 下发命令协议（触发周期日志）

### 3.1 下发格式

```json
{
  "type": "act",
  "cmd": "report_cycle_logs",
  "val": {
    "token": "log-20260425-0001",
    "max_events": 200
  }
}
```

字段要求：
- `type` 必须为 `act`
- `cmd` 必须为 `report_cycle_logs`
- `val` 必须为对象
- `val` 中必须包含非空 token（`token` / `tk` / `nonce` 任一）
- `max_events` 可选，正整数；若缺省则发送全部 pending 事件

### 3.2 token 防重放行为

设备端对控制 token 维护 TTL 去重窗口（默认 10 分钟）：
- 若 token 首次出现：正常执行命令
- 若 token 在 TTL 内重复：不重复执行业务，直接 ACK，`extra.dup=1`

服务端建议：
- 每次控制命令使用全局唯一 token
- 以 token 作为“命令请求幂等键”

## 4. 设备处理流程（端到端）

1. 收到 `report_cycle_logs` 命令，提取 `max_events` 与 token。
2. 校验 MQTT 连接状态：
   - 未连接：不发送、不清队列，返回 `ok=0, reason=mqtt_not_connected`
3. 加载本地队列（FIFO），计算 `pending_before`。
4. 按 `max_events` 截取待发送事件集 `items_to_send`。
5. 聚合形成 `d.data`（见第 5 章）。
6. 组包 `{"t":"cycle_log","d":...,"ts":...}` 并 CBOR 编码。
7. 调用 `publish_raw(payload_bin)`：
   - 失败：返回 `ok=0, reason=publish_raw_failed`，队列不变
   - 成功：仅移除已发送切片，剩余保留，返回 `ok=1`
8. 发送 ACK（JSON），`extra` 透传本次结果。

## 5. cycle_log 上报消息结构（CBOR 解码后）

### 5.1 外层结构

```json
{
  "t": "cycle_log",
  "d": {
    "device_id": "866123456789012",
    "token": "log-20260425-0001",
    "totals": {
      "reboot_total": 12,
      "watchdog_trigger_total": 2
    },
    "data": {}
  },
  "ts": 1714026600
}
```

### 5.2 `d.data` 明细结构

```json
{
  "mode_switches": [
    { "ts": 1714020000, "mode": "normal" }
  ],
  "mqtt_connect_attempts": {
    "connect_ok": 3,
    "connect_fail": 1,
    "tx_ok": 24,
    "tx_fail": 2,
    "tx_bytes_total": 5800,
    "connect_fail_ts": [1714020015],
    "tx_fail_ts": [1714020102, 1714020408]
  },
  "gnss_attempts": [
    {
      "open_ts": 1714020200,
      "method": "periodic",
      "success": 1,
      "ttff_s": 13.0
    }
  ],
  "charging_sessions": [
    { "start_ts": 1714010000, "end_ts": 1714017200 }
  ],
  "watchdog_triggers": [
    { "ts": 1714019900, "reason": "mqtt_idle_timeout" }
  ],
  "device_reboots": [
    { "ts": 1714020000, "total_reboots": 12 }
  ],
  "vehicle_events": [
    {
      "kind": "vehicle_state",
      "old_state": "unknown",
      "new_state": "stopped",
      "ts": 1714020300
    },
    {
      "kind": "impact_collision",
      "lin_mag_mps2": 27.31,
      "ts": 1714020315
    }
  ]
}
```

## 6. 字段字典与类型约束

### 6.1 外层与基础字段

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `t` | string | Y | 固定 `cycle_log` |
| `d.device_id` | string | Y | 设备唯一标识 |
| `d.token` | string/null | N | 命令 token 回显 |
| `d.totals.reboot_total` | int | Y | 设备累计重启次数 |
| `d.totals.watchdog_trigger_total` | int | Y | 累计 watchdog 触发次数 |
| `ts` | int | Y | 设备发送时间（Unix 秒） |

### 6.2 `mode_switches`

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `ts` | int | Y | 模式切换时间 |
| `mode` | string | Y | 模式名 |

### 6.3 `mqtt_connect_attempts`

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `connect_ok` | int | Y | MQTT connect 成功次数 |
| `connect_fail` | int | Y | MQTT connect 失败次数 |
| `tx_ok` | int | Y | `publish_raw` 发送成功次数 |
| `tx_fail` | int | Y | `publish_raw` 发送失败次数 |
| `tx_bytes_total` | int | Y | 发送字节累计 |
| `connect_fail_ts` | int[] | Y | connect 失败时间戳列表 |
| `tx_fail_ts` | int[] | Y | tx 失败时间戳列表 |

### 6.4 `gnss_attempts`

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `open_ts` | int | Y | 定位尝试开始时间 |
| `method` | string | Y | 定位方式（如 `periodic`） |
| `success` | int | Y | `1` 成功，`0` 失败 |
| `ttff_s` | float/null | N | 首定位耗时（秒） |

### 6.5 `charging_sessions`

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `start_ts` | int | Y | 充电开始时间 |
| `end_ts` | int | Y | 充电结束时间 |

### 6.6 `watchdog_triggers`

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `ts` | int | Y | 触发时间 |
| `reason` | string/null | N | 触发原因 |

### 6.7 `device_reboots`

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `ts` | int | Y | 重启记录时间 |
| `total_reboots` | int | Y | 当时累计重启次数 |

### 6.8 `vehicle_events`

支持 `kind`：
- `vehicle_state`
- `minor_disturbance`
- `harsh_dynamics`
- `impact_collision`

通用字段：

| 字段 | 类型 | 必填 | 说明 |
|---|---|---|---|
| `kind` | string | Y | 事件类型 |
| `ts` | int | Y | 事件时间 |

按类型扩展：
- `vehicle_state`：建议解析 `old_state/new_state`
- 其余动态类：常见 `lin_mag_mps2`（设备端会保留两位小数）

## 7. ACK/ERR 回执格式（JSON）

### 7.1 成功/失败 ACK

```json
{
  "type": "act",
  "cmd": "ack",
  "val": {
    "device_id": "866123456789012",
    "ok": 1,
    "ts": 1714026601,
    "req": {
      "type": "act",
      "cmd": "report_cycle_logs"
    },
    "token": "log-20260425-0001",
    "extra": {
      "ok": 1,
      "reported": 200,
      "pending_before": 380,
      "pending_after": 180
    }
  }
}
```

`val.extra` 字段说明：

| 字段 | 类型 | 说明 |
|---|---|---|
| `ok` | int | 1=周期日志发送成功，0=失败 |
| `reported` | int | 本次已发送事件条数 |
| `pending_before` | int | 发送前队列总数 |
| `pending_after` | int | 发送后剩余条数 |
| `reason` | string | 失败原因（失败时出现） |

常见 `reason`：
- `mqtt_not_connected`
- `publish_raw_failed`
- `exception`

### 7.2 ERR（协议错误）

若命令格式非法（如缺 token / 缺 type），设备返回：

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
    "ts": 1714026601
  }
}
```

## 8. 服务端处理建议（强烈建议）

### 8.1 幂等策略

- **命令幂等**：以 `token + device_id + cmd` 作为幂等键
- **数据幂等**：以 `device_id + 上报ts + token` 作为批次幂等键
- 同 token 重复命令可能出现 `extra.dup=1`；服务端应识别为“已处理过”

### 8.2 入库模型建议

建议分两层：
- **批次表（cycle_log_batch）**：存外层与 totals、ACK 结果
- **明细表**：按数组拆分入库（mode_switches/gnss_attempts/...）

最小字段建议：
- 批次：`device_id`、`token`、`batch_ts`、`reported`、`pending_before`、`pending_after`、`raw_payload`
- 明细：`device_id`、`batch_ts`、`event_type`、`event_ts`、`event_json`

### 8.3 告警建议

可建立以下告警规则：
- `watchdog_triggers` 高频增长
- `mqtt_connect_attempts.connect_fail` 或 `tx_fail` 持续升高
- `gnss_attempts.success` 长时间低于阈值
- `device_reboots` 短时间激增

## 9. 典型时序（联调视角）

1. 云端下发 `report_cycle_logs`（携带唯一 token）
2. 设备上报 `cycle_log`（CBOR）到 data topic
3. 设备发送 ACK（JSON），`extra` 中给出本次报告结果
4. 云端完成批次入库与状态落账
5. 若 `pending_after > 0`，可继续下发下一次请求（可带更大 `max_events`）

## 10. 联调与验收清单

- 能正确区分并解析同一 topic 中的 CBOR telemetry 与 JSON ACK
- `report_cycle_logs` 命令在缺 token 时返回 `err/missing_token`
- 指定 `max_events` 时，`reported <= max_events`
- 失败场景（断网）不会清空队列，`pending_after == pending_before`
- 成功场景会减少队列，且 `pending_after = pending_before - reported`
- 同 token 重放返回 ACK 且 `extra.dup=1`，业务不重复执行

## 11. 兼容性与注意事项

- 周期日志内部存储在设备侧使用 CBOR 文件，掉电恢复后可继续补发。
- `vehicle_events` 在上报前会做字段清洗（移除历史兼容冗余字段）。
- 当前 `MAX_EVENTS` 上限为 1500，超过后按“保留最新”策略截断。
- 设备端实际字段应以最新固件实现为准，服务端需对未知字段保持向后兼容（忽略而非报错）。


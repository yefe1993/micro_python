# MQTT 命令对照表

本文档基于当前代码实现（`app/mqtt_client.py`）整理，覆盖设备端已支持的 MQTT 控制命令。

## 1. Topic 对照

| 方向 | Topic 模板 | 说明 |
|---|---|---|
| 云端下发 | `device/{device_id}/control` | 设备订阅的控制通道 |
| 设备上报 | `device/{device_id}/data` | 设备上报数据、命令回执（ack/err）通道 |

---

## 2. 控制报文统一格式

云端下发控制命令 JSON 必须满足：

```json
{
  "type": "reg|mode|ota|act",
  "cmd": "具体命令",
  "val": {
    "token": "唯一令牌(或 tk / nonce)"
  }
}
```

### 强约束

1. 必须包含长键：`type`、`cmd`、`val`。  
2. 不允许短键：`t`、`c`、`v`。  
3. `val` 必须是 JSON 对象。  
4. `val` 中必须包含非空 `token`（或 `tk`、`nonce`）。  
5. token 在 TTL 窗口内重复时，设备不重复执行业务，只回 `ack`（`extra.dup=1`）。

---

## 3. 命令对照表（控制面）

> 说明：未注册阶段仅允许 `type=reg` 且 `cmd=register|reg`，其余命令会回 `err(not_registered)`。

| type | cmd | val 关键字段 | 行为 | 成功回执 |
|---|---|---|---|---|
| `reg` | `register` / `reg` | `token` | 完成注册、持久化标记，切到 `normal`，启动定位，并尝试触发一次心跳 | `type=reg, cmd=ack` |
| `mode` | `normal` | `token` | 切换普通模式，蜂鸣一次，开启定位 | `type=mode, cmd=ack` |
| `mode` | `power_saving` | `token` | 切换省电模式，短蜂鸣 | `type=mode, cmd=ack` |
| `mode` | `find_car` | `token` | 进入寻车模式，蜂鸣提示；默认 5 分钟自动关闭并回 `normal` | `type=mode, cmd=ack` |
| `mode` | `find_car_delay` | `token` | 仅在寻车模式生效；每次延长 5 分钟（300s） | `type=mode, cmd=ack` |
| `mode` | `find_car_off` | `token` | 退出寻车模式，恢复到进入寻车前的模式 | `type=mode, cmd=ack` |
| `ota` | （当前代码未强校验，建议自定义如 `start`） | `token` + OTA 参数 | 满足 OTA 参数即触发 `OTA/Start` | `type=ota, cmd=ack` |
| `act` | `report_cycle_logs` | `token`, `max_events`(可选) | 触发周期日志上报并清理 | `type=act, cmd=ack` |
| `act` | `gnss` | `token`, `enable`（也支持 `v/value/on`） | 打开/关闭 GNSS | `type=act, cmd=ack` |
| `act` | `buzzer` | `token`, `pattern`（也支持 `p/val`） | `1`=单次鸣叫，`2`=连续鸣叫 | `type=act, cmd=ack` |
| `act` | `led` | `token`, `val`（也支持 `led/pattern`，必须为数组） | LED 控制（单组或多组） | `type=act, cmd=ack` |
| `act` | `loc_once` | `token` + 单次定位参数（可空对象） | 触发一次定位；若忙则回错 | `type=act, cmd=ack` |

---

## 4. OTA 参数说明（`type=ota`）

`val` 去除 token 后，满足以下任一条件即被接受：

1. 固件包：
```json
{ "type": "firmware", "url": "http://..." }
```
2. 档案包：
```json
{ "type": "archive", "url": "http://..." }
```
3. 文件清单：
```json
{ "files": [...], "urls": [...] }
```

---

## 5. 回执格式

### 5.1 成功/失败 ACK（统一）

```json
{
  "type": "<请求的type>",
  "cmd": "ack",
  "val": {
    "device_id": "<device_id>",
    "ok": 1,
    "ts": 1710000000,
    "req": {
      "type": "<请求type>",
      "cmd": "<请求cmd>"
    },
    "token": "<原token>",
    "extra": {}
  }
}
```

`ok` 为 `0` 表示该命令执行失败（例如 `report_cycle_logs` 内部失败会通过 `ok=0` 体现）。

### 5.2 错误回执 ERR（统一）

```json
{
  "type": "err",
  "cmd": "bad_request",
  "val": {
    "reason": "错误原因码",
    "detail": {},
    "device_id": "<device_id>",
    "ts": 1710000000
  }
}
```

常见 `reason`：
- `missing_keys`
- `short_keys_not_allowed`
- `missing_token`
- `not_registered`
- `unknown_type`
- `unknown_mode_cmd`
- `unknown_act_cmd`
- `bad_ota_val`
- `bad_gnss_val`
- `bad_buzzer_val`
- `bad_led_val`
- `loc_once_busy`

---

## 6. 下发示例

### 6.1 注册
```json
{
  "type": "reg",
  "cmd": "register",
  "val": {
    "token": "reg-20260416-0001"
  }
}
```

### 6.2 切换省电模式
```json
{
  "type": "mode",
  "cmd": "power_saving",
  "val": {
    "token": "mode-20260416-0002"
  }
}
```

### 6.3 开启寻车模式
```json
{
  "type": "mode",
  "cmd": "find_car",
  "val": {
    "token": "find-20260416-0003"
  }
}
```

### 6.4 关闭寻车模式
```json
{
  "type": "mode",
  "cmd": "find_car_off",
  "val": {
    "token": "find-20260416-0004"
  }
}
```

### 6.4a 寻车延时 5 分钟
```json
{
  "type": "mode",
  "cmd": "find_car_delay",
  "val": {
    "token": "find-20260416-0004a"
  }
}
```

### 6.5 OTA（firmware）
```json
{
  "type": "ota",
  "cmd": "start",
  "val": {
    "token": "ota-20260416-0005",
    "type": "archive",
    "url": "http://ota.pawtrackerx.com/1.1.1.tar.gz"
  }
}
```

### 6.6 单次定位
```json
{
  "type": "act",
  "cmd": "loc_once",
  "val": {
    "token": "loc-20260416-0006",
    "timeout_s": 30
  }
}
```

### 6.7 获取周期日志
```json
{
  "type": "act",
  "cmd": "report_cycle_logs",
  "val": {
    "token": "log-20260416-0007",
    "max_events": 100
  }
}
```

> 说明：当前实现中“获取周期日志”命令名是 `report_cycle_logs`，设备会执行“上报并清理”。


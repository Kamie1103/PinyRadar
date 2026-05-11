# Gimbal Fault Reason Codes

云台故障日志里的 `reasonFlags` 是位掩码，可能同时包含多个原因。

常用查看位置：

```cpp
GIMBAL::DebugData::faultLog.latestHeader.reasonFlags
GIMBAL::DebugData::faultLog.triggerWindow[i].reasonFlags
```

`latestHeader.reasonFlags` 表示这条日志的总触发原因。`triggerWindow[i].reasonFlags` 表示具体某一帧样本的触发原因。

## 错误码表

| Hex | Bit | 名称 | 含义 |
| --- | ---: | --- | --- |
| `0x00000001` | 0 | `YAW_ERROR` | yaw 电机 `error_state` 从 0 变为非 0 |
| `0x00000002` | 1 | `PITCH_ERROR` | pitch 电机 `error_state` 从 0 变为非 0 |
| `0x00000004` | 2 | `YAW_ENCODER_ERROR` | yaw 电机编码器错误，`error_state & 0x6000 != 0` |
| `0x00000008` | 3 | `PITCH_ENCODER_ERROR` | pitch 电机编码器错误，`error_state & 0x6000 != 0` |
| `0x00000010` | 4 | `VISION_NON_FINITE` | 上位机目标角出现 NaN 或 Inf |
| `0x00000020` | 5 | `VISION_TARGET_CLAMPED` | 上位机目标角超过软件限位，被限幅 |
| `0x00000040` | 6 | `VISION_SETZERO` | 上位机触发设置零点 |
| `0x00000080` | 7 | `VISION_MOTOR_RESET` | 上位机触发电机复位 |
| `0x00000100` | 8 | `VISION_RX_DROP` | 视觉接收队列丢包计数变化 |
| `0x00000200` | 9 | `YAW_CAN_TX_FAIL` | yaw 电机 CAN 发送失败计数变化 |
| `0x00000400` | 10 | `PITCH_CAN_TX_FAIL` | pitch 电机 CAN 发送失败计数变化 |
| `0x00000800` | 11 | `CAN_TX_FAIL` | CAN 总发送失败计数变化 |
| `0x00001000` | 12 | `CAN_BUS_OFF` | CAN bus off 计数变化 |
| `0x00002000` | 13 | `CAN_ERROR_STATUS` | CAN error status 计数变化 |
| `0x00004000` | 14 | `VISION_TIMESTAMP_ANOMALY` | 上位机时间戳倒退，或连续重复超过保护阈值 |
| `0x00008000` | 15 | `VISION_TARGET_SLEW_LIMITED` | 上位机目标角跳变过大，被下位机限速 |
| `0x00010000` | 16 | `VISION_COMMAND_COOLDOWN` | setzero 或 motorReset 后处于冷却保护 |
| `0x00020000` | 17 | `MOTOR_ERROR_STOP` | 检测到电机错误后，下位机进入 STOP 保护 |
| `0x00040000` | 18 | `VISION_SETZERO_DEBOUNCE` | setzero 命令进入防抖确认 |
| `0x00080000` | 19 | `VISION_MOTOR_RESET_DEBOUNCE` | motorReset 命令进入防抖确认 |

## 快速判断

yaw 编码器错误：

```cpp
reasonFlags & 0x00000004
```

pitch 编码器错误：

```cpp
reasonFlags & 0x00000008
```

上位机目标跳变过大：

```cpp
reasonFlags & 0x00008000
```

上位机时间戳异常：

```cpp
reasonFlags & 0x00004000
```

CAN 相关异常：

```cpp
reasonFlags & (0x00000200 | 0x00000400 | 0x00000800 | 0x00001000 | 0x00002000)
```

## 组合示例

例如：

```cpp
reasonFlags = 0x00020005
```

拆开为：

| Hex | 名称 | 含义 |
| --- | --- | --- |
| `0x00000001` | `YAW_ERROR` | yaw 电机报错 |
| `0x00000004` | `YAW_ENCODER_ERROR` | yaw 编码器错误 |
| `0x00020000` | `MOTOR_ERROR_STOP` | 下位机进入电机错误 STOP 保护 |

结论：yaw 电机出现编码器相关错误，下位机已停止继续发送位置控制命令。

## 排查顺序

1. 先看 `faultLog.latestHeader.reasonFlags`，确定总触发原因。
2. 再看 `faultLog.triggerWindow` 中哪一帧的 `reasonFlags` 先变为非 0。
3. 如果是编码器错误，重点看触发前的 `pcYawDeg`、`targetYawRad`、`measuredYawRad`、`yawVelocityRadps`、`yawCurrentA`、`yawErrorState`。
4. 如果是 CAN 相关错误，重点看 `yawTxFailCount`、`pitchTxFailCount`、`canTxFailCount`、`canBusOffCount`、`canErrorStatusCount`。
5. 如果是上位机数据保护，重点看 `pcTimestamp`、`pcYawDeg`、`pcPitchDeg`、`pcEnable`、`pcSetzero`、`pcMotorReset`。
